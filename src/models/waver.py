import asyncio
from typing import Any, ClassVar, Dict, Mapping, Optional, Sequence, Tuple, cast

from google.protobuf.struct_pb2 import Struct
from typing_extensions import Self

from viam.components.gripper import Gripper
from viam.components.switch import Switch
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.services.vision import Vision
from viam.utils import ValueTypes, struct_to_dict

# Implicit dependency names (must match resources on the machine — configure the same in the service config).
_DEP_SWITCH = "rdk:component:switch/multi-position-switch"
_DEP_VISION = "rdk:service:vision/vision-1"
_DEP_GRIPPER = "rdk:component:gripper/so101-gripper"


def _resource_by_short_name(
    dependencies: Mapping[ResourceName, ResourceBase], short_name: str
) -> ResourceBase:
    for rn, res in dependencies.items():
        if rn.name == short_name:
            return res
    raise ValueError(
        f"Missing required dependency named {short_name!r}. "
        "Check implicit dependencies and resource names on the machine."
    )


def _attrs(config: ComponentConfig) -> Dict[str, Any]:
    at = config.attributes
    if at is None or not isinstance(at, Struct) or not at.fields:
        return {}
    return dict(struct_to_dict(at))


class Waver(Generic, EasyResource):
    # To enable debug-level logging, either run viam-server with the --debug option,
    # or configure your resource/machine to display debug logs.
    MODEL: ClassVar[Model] = Model(ModelFamily("mattmacf", "arm-waver"), "waver")

    _run_task: Optional[asyncio.Task[None]]

    @classmethod
    def new(
        cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]
    ) -> Self:
        self = super().new(config, dependencies)
        self._run_task = None
        attrs = _attrs(config)

        self._switch = cast(Switch, _resource_by_short_name(dependencies, "multi-position-switch"))
        self._vision = cast(Vision, _resource_by_short_name(dependencies, "vision-1"))
        self._gripper = cast(Gripper, _resource_by_short_name(dependencies, "so101-gripper"))

        self._camera_name = str(attrs.get("camera_name", "usb-camera"))
        self._target_class = str(attrs.get("target_class", "Person"))
        self._wave_times = int(attrs.get("wave_times", 3))
        self._chomp_times = int(attrs.get("chomp_times", 2))
        self._poll_interval_s = float(attrs.get("poll_interval_s", 1.0))

        self._run_task = asyncio.get_running_loop().create_task(self._run_loop())
        self.logger.info(
            "Waver started: camera=%s target=%s wave=%s chomp=%s",
            self._camera_name,
            self._target_class,
            self._wave_times,
            self._chomp_times,
        )
        return self

    @classmethod
    def validate_config(
        cls, config: ComponentConfig
    ) -> Tuple[Sequence[str], Sequence[str]]:
        """Required implicit dependencies: multi-position switch, vision service, gripper."""
        return (
            [_DEP_SWITCH, _DEP_VISION, _DEP_GRIPPER],
            [],
        )

    async def stop(
        self,
        *,
        extra: Optional[Mapping[str, Any]] = None,
        timeout: Optional[float] = None,
        **kwargs: Any,
    ) -> None:
        if self._run_task is not None and not self._run_task.done():
            self._run_task.cancel()
            try:
                await self._run_task
            except asyncio.CancelledError:
                pass
        self._run_task = None
        self.logger.info("Waver stopped")

    async def _run_loop(self) -> None:
        current_detection: Optional[str] = None
        try:
            pos = await self._switch.get_position()
            self.logger.info("Switch position: %s", pos)
        except Exception:
            self.logger.exception("Initial switch read failed")

        while True:
            try:
                await asyncio.sleep(self._poll_interval_s)
                detections = await self._vision.get_detections_from_camera(
                    self._camera_name
                )
                if len(detections) > 0:
                    det = detections[0]
                    next_detection = det.class_name
                    self.logger.info("Vision detection: %s", next_detection)
                else:
                    next_detection = None
                    self.logger.debug("No detections (empty frame)")

                if (
                    next_detection != current_detection
                    and next_detection == self._target_class
                ):
                    await self._wave(self._wave_times)
                    await self._chomp(self._chomp_times)
                current_detection = next_detection
            except asyncio.CancelledError:
                raise
            except Exception:
                self.logger.exception("Waver loop error")
                await asyncio.sleep(self._poll_interval_s)

    async def _wave(self, wave_times: int) -> None:
        self.logger.info("Waving ×%s — %s detected!", wave_times, self._target_class)
        await self._switch.set_position(0)
        await asyncio.sleep(0.1)
        for _ in range(wave_times):
            get_position = await self._switch.get_position()
            if get_position == 0:
                await self._switch.set_position(1)
            else:
                await self._switch.set_position(0)
            await asyncio.sleep(0.1)

    async def _chomp(self, chomp_times: int) -> None:
        self.logger.info("Chomping ×%s", chomp_times)
        await self._switch.set_position(2)
        await asyncio.sleep(0.1)
        for _ in range(chomp_times):
            await self._gripper.open()
            await asyncio.sleep(0.1)
            await self._gripper.grab()
            await asyncio.sleep(0.1)

    async def do_command(
        self,
        command: Mapping[str, ValueTypes],
        *,
        timeout: Optional[float] = None,
        **kwargs: Any,
    ) -> Mapping[str, ValueTypes]:
        if not command:
            return {
                "running": True,
                "task_done": self._run_task.done() if self._run_task else True,
            }
        if "status" in command:
            return {
                "running": self._run_task is not None and not self._run_task.done(),
                "camera_name": self._camera_name,
                "target_class": self._target_class,
            }
        self.logger.warning("Unknown do_command keys: %s", list(command.keys()))
        return {"ok": False, "error": "unknown_command"}
