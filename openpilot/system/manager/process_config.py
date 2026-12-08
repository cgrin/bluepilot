import functools
import os
import operator
import platform

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.bluepilot import is_bluepilot  # BluePilot
from openpilot.bluepilot.system.cangps_fallback import can_gps_selected, vehicle_key
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.system.manager.process import PythonProcess, NativeProcess, DaemonProcess
from openpilot.common.hardware.hw import Paths

from openpilot.sunnypilot.mapd.mapd_manager import MAPD_PATH

from openpilot.sunnypilot.models.helpers import get_active_model_runner
from openpilot.sunnypilot.sunnylink.utils import sunnylink_need_register, sunnylink_ready, use_sunnylink_uploader

WEBCAM = os.getenv("USE_WEBCAM") is not None

def driverview(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started or params.get_bool("IsDriverViewEnabled")

def notcar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and CP.notCar

def iscar(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not CP.notCar

def logging(started: bool, params: Params, CP: car.CarParams) -> bool:
  run = (not CP.notCar) or not params.get_bool("DisableLogging")
  return started and run

def ublox_available() -> bool:
  return os.path.exists('/dev/ttyHS0') and not os.path.exists('/persist/comma/use-quectel-gps')

@functools.cache
def prev_route_car() -> tuple[str, str]:
  """The (brand, vehicle key) recorded on the previous drive, or ("", "") if there isn't one.

  manager evaluates process gates against the live `carParams` message, which card only
  publishes once it has fingerprinted the car -- about six seconds into a boot. Any gate
  that keys off the brand is therefore wrong for those six seconds, which is long enough
  for ubloxd/pigeond to start, claim gpsLocationExternal, and be killed again.
  CarParamsPersistent is written by card on every drive and survives reboots, so on any
  boot after the first in a given car it supplies the brand immediately.

  Cached for the life of the process: card is the only writer, and by the time it has run
  the live CP is available and takes precedence below anyway.
  """
  cp_bytes = Params().get("CarParamsPersistent")
  if cp_bytes is None:
    return "", ""
  try:
    CP = messaging.log_from_bytes(cp_bytes, car.CarParams)
  except Exception:
    cloudlog.exception("process_config: failed to deserialize CarParamsPersistent")
    return "", ""
  return CP.brand, vehicle_key(CP)

def _car_identity(CP: car.CarParams) -> tuple[str, str]:
  # Prefer the live CP; fall back to the last drive's only while card is still
  # fingerprinting, so ubloxd never gets a head start on the topic cangpsd is about to own.
  prev_brand, prev_key = prev_route_car()
  return (CP.brand or prev_brand), (vehicle_key(CP) or prev_key)


def can_gps_capable(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Could CAN GPS work here at all? Ford is the only brand whose DBC carries a fix.

  Deliberately not gated on ublox_available(). It was, back when cangpsd hardcoded
  gpsLocationExternal -- where that probe is false every consumer reads gpsLocation instead,
  so the publish reached nobody and the toggle only looked like it worked. cangpsd now
  resolves its topic through get_gps_location_service(), the same call the consumers make,
  so it is useful either way; whichever device GPS daemon owns that topic yields below.
  """
  brand, _ = _car_identity(CP)
  return started and brand == "ford"


def cangpsd(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Run the daemon -- as the publisher when it is the selected source, else as an observer.

  Two independent flags, so the automatic path can be trialled without disturbing anyone
  relying on the manual one. FordPrefUseVehicleGps forces CAN GPS on, as it always has;
  FordPrefAutoVehicleGps hands the choice to cangps_fallback, which needs the daemon
  running even while the device receiver still owns the topic, so it has something to
  compare against.
  """
  if not can_gps_capable(started, params, CP):
    return False
  return params.get_bool("FordPrefUseVehicleGps") or params.get_bool("FordPrefAutoVehicleGps")


def can_gps_publishing(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Does cangpsd own the GPS topic right now? If so the device GPS daemon stands down.

  Which daemon that is follows ublox_available(): ubloxd/pigeond when it is true, qcomgpsd
  when it is not. Both gates below consult this, and observer mode deliberately does not
  reach it -- an observer publishes nothing, so nothing has to yield to it.
  """
  if not can_gps_capable(started, params, CP):
    return False
  if params.get_bool("FordPrefUseVehicleGps"):
    return True
  if not params.get_bool("FordPrefAutoVehicleGps"):
    return False
  _, key = _car_identity(CP)
  return can_gps_selected(params, key)

def ublox(started: bool, params: Params, CP: car.CarParams) -> bool:
  use_ublox = ublox_available()
  if use_ublox != params.get_bool("UbloxAvailable"):
    params.put_bool("UbloxAvailable", use_ublox, block=True)
  # Gate only the ubloxd/pigeond process start here; the UbloxAvailable param above stays driven
  # by raw ublox_available() so gpsLocationExternal/gpsLocation routing (common/gps.py,
  # locationd.cc) is unaffected by whether cangpsd is providing GPS instead. cangpsd reads
  # that same routing to pick its topic, so flipping the param here would move it too.
  return started and use_ublox and not can_gps_publishing(started, params, CP)

def joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("JoystickDebugMode")

def not_joystick(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("JoystickDebugMode")

def long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LongitudinalManeuverMode")

def lat_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("LateralManeuverMode")

def not_long_maneuver(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and not params.get_bool("LongitudinalManeuverMode")

def qcomgps(started: bool, params: Params, CP: car.CarParams) -> bool:
  # Yield gpsLocation to cangpsd when it is the selected source, mirroring what the ublox
  # gate does for ubloxd/pigeond. msgq allows only one publisher per topic.
  return started and not ublox_available() and not can_gps_publishing(started, params, CP)

def always_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  return True

def only_onroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started

def navigation(started: bool, params: Params, CP: car.CarParams) -> bool:
  return started and params.get_bool("NavigationEnabled")

def only_offroad(started: bool, params: Params, CP: car.CarParams) -> bool:
  return not started

def livestream(started: bool, params: Params, CP: car.CarParams) -> bool:
  return params.get_bool("IsLiveStreaming")

def use_copyparty(started, params, CP: car.CarParams) -> bool:
  return bool(params.get_bool("EnableCopyparty"))

def sunnylink_ready_shim(started, params, CP: car.CarParams) -> bool:
  """Shim for sunnylink_ready to match the process manager signature."""
  return sunnylink_ready(params)

def sunnylink_need_register_shim(started, params, CP: car.CarParams) -> bool:
  """Shim for sunnylink_need_register to match the process manager signature."""
  return sunnylink_need_register(params)

def use_sunnylink_uploader_shim(started, params, CP: car.CarParams) -> bool:
  """Shim for use_sunnylink_uploader to match the process manager signature."""
  return use_sunnylink_uploader(params)

def is_tinygrad_model(started, params, CP: car.CarParams) -> bool:
  """Check if the active model runner is tinygrad."""
  return bool(get_active_model_runner(params, not started) == custom.ModelManagerSP.Runner.tinygrad)

def is_stock_model(started, params, CP: car.CarParams) -> bool:
  """Check if the active model runner is stock."""
  return bool(get_active_model_runner(params, not started) == custom.ModelManagerSP.Runner.stock)

def mapd_ready(started: bool, params: Params, CP: car.CarParams) -> bool:
  return bool(os.path.exists(Paths.mapd_root()))

def uploader_ready(started: bool, params: Params, CP: car.CarParams) -> bool:
  if not params.get_bool("OnroadUploads"):
    return only_offroad(started, params, CP)

  return always_run(started, params, CP)

def or_(*fns):
  return lambda *args: operator.or_(*(fn(*args) for fn in fns))

def and_(*fns):
  return lambda *args: operator.and_(*(fn(*args) for fn in fns))

procs = [
  DaemonProcess("manage_athenad", "openpilot.system.athena.manage_athenad", "AthenadPid"),

  NativeProcess("loggerd", "openpilot/system/loggerd", ["./loggerd"], logging),
  NativeProcess("encoderd", "openpilot/system/loggerd", ["./encoderd"], only_onroad),
  NativeProcess("stream_encoderd", "openpilot/system/loggerd", ["./encoderd", "--stream"], or_(livestream, notcar)),
  PythonProcess("logmessaged", "openpilot.system.logmessaged", always_run),

  NativeProcess("camerad", "openpilot/system/camerad", ["./camerad"], or_(driverview, livestream), enabled=not WEBCAM),
  PythonProcess("webcamerad", "openpilot.system.camerad.webcam.camerad", driverview, enabled=WEBCAM),
  PythonProcess("proclogd", "openpilot.system.proclogd", only_onroad, enabled=platform.system() != "Darwin"),
  PythonProcess("journald", "openpilot.system.journald", only_onroad, platform.system() != "Darwin"),
  PythonProcess("micd", "openpilot.system.micd", iscar),
  PythonProcess("timed", "openpilot.system.timed", always_run, enabled=not PC),

  PythonProcess("modeld", "openpilot.selfdrive.modeld.modeld", and_(only_onroad, is_stock_model)),
  PythonProcess("navd", "openpilot.selfdrive.navigation.navd", navigation),
  PythonProcess("mapsd", "openpilot.selfdrive.navigation.mapsd", navigation),
  PythonProcess("dmonitoringmodeld", "openpilot.selfdrive.modeld.dmonitoringmodeld", driverview, enabled=(WEBCAM or not PC)),

  PythonProcess("sensord", "openpilot.system.sensord.sensord", only_onroad, enabled=not PC),
  PythonProcess("ui", "openpilot.selfdrive.ui.ui", always_run),
  # BluePilot: a BluePilot subclass for custom sounds and theme packs; upstream soundd is unchanged
  PythonProcess("soundd", "openpilot.selfdrive.ui.bp.soundd_bp" if is_bluepilot() else "openpilot.selfdrive.ui.soundd", driverview),
  PythonProcess("locationd", "openpilot.selfdrive.locationd.locationd", only_onroad),
  NativeProcess("_pandad", "openpilot/selfdrive/pandad", ["./pandad"], always_run, enabled=False),
  PythonProcess("calibrationd", "openpilot.selfdrive.locationd.calibrationd", only_onroad),
  PythonProcess("torqued", "openpilot.selfdrive.locationd.torqued", only_onroad),
  PythonProcess("controlsd", "openpilot.selfdrive.controls.controlsd", and_(not_joystick, iscar)),
  PythonProcess("joystickd", "openpilot.tools.joystick.joystickd", or_(joystick, notcar)),
  PythonProcess("selfdrived", "openpilot.selfdrive.selfdrived.selfdrived", only_onroad),
  PythonProcess("card", "openpilot.selfdrive.car.card", only_onroad),
  PythonProcess("deleter", "openpilot.system.loggerd.deleter", always_run),
  PythonProcess("dmonitoringd", "openpilot.selfdrive.monitoring.dmonitoringd", driverview, enabled=(WEBCAM or not PC)),
  PythonProcess("qcomgpsd", "openpilot.system.qcomgpsd.qcomgpsd", qcomgps, enabled=COMMA_HARDWARE),
  PythonProcess("pandad", "openpilot.selfdrive.pandad.pandad", always_run),
  PythonProcess("paramsd", "openpilot.selfdrive.locationd.paramsd", only_onroad),
  PythonProcess("lagd", "openpilot.selfdrive.locationd.lagd", only_onroad),
  PythonProcess("ubloxd", "openpilot.system.ubloxd.ubloxd", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("pigeond", "openpilot.system.ubloxd.pigeond", ublox, enabled=COMMA_HARDWARE),
  PythonProcess("plannerd", "openpilot.selfdrive.controls.plannerd", not_long_maneuver),
  PythonProcess("maneuversd", "openpilot.tools.longitudinal_maneuvers.maneuversd", long_maneuver),
  PythonProcess("lateral_maneuversd", "openpilot.tools.lateral_maneuvers.lateral_maneuversd", lat_maneuver),
  PythonProcess("radard", "openpilot.selfdrive.controls.radard", only_onroad),
  PythonProcess("hardwared", "openpilot.system.hardware.hardwared", always_run),
  PythonProcess("modem", "openpilot.common.hardware.comma.modem", always_run, enabled=COMMA_HARDWARE),
  PythonProcess("tombstoned", "openpilot.system.tombstoned", always_run, enabled=not PC),
  PythonProcess("updated", "openpilot.system.updated.updated", only_offroad, enabled=not PC),
  PythonProcess("uploader", "openpilot.system.loggerd.uploader", uploader_ready),
  PythonProcess("statsd", "openpilot.sunnypilot.system.statsd", always_run),

  # debug procs
  NativeProcess("bridge", "openpilot/cereal/messaging", ["./bridge"], notcar),
  PythonProcess("webrtcd", "openpilot.system.webrtc.webrtcd", or_(livestream, notcar)),
  PythonProcess("joystick", "openpilot.tools.joystick.joystick_control", and_(joystick, iscar)),

  # sunnylink <3
  DaemonProcess("manage_sunnylinkd", "openpilot.sunnypilot.sunnylink.athena.manage_sunnylinkd", "SunnylinkdPid"),
  PythonProcess("sunnylink_registration_manager", "openpilot.sunnypilot.sunnylink.registration_manager", sunnylink_need_register_shim),
  PythonProcess("statsd_sp", "openpilot.sunnypilot.sunnylink.statsd", and_(always_run, sunnylink_ready_shim)),
]

# sunnypilot
procs += [
  # Models
  PythonProcess("models_manager", "openpilot.sunnypilot.models.manager", only_offroad),
  NativeProcess("modeld_tinygrad", "openpilot/sunnypilot/modeld_v2", ["./modeld"], and_(only_onroad, is_tinygrad_model)),
  PythonProcess("modeld_warmup", "openpilot.sunnypilot.modeld_v2.warmup", only_offroad),

  # Backup
  PythonProcess("backup_manager", "openpilot.sunnypilot.sunnylink.backups.manager", and_(only_offroad, sunnylink_ready_shim)),

  # mapd
  NativeProcess("mapd", Paths.mapd_root(), ["bash", "-c", f"{MAPD_PATH} > /dev/null 2>&1"], mapd_ready),
  PythonProcess("mapd_manager", "openpilot.sunnypilot.mapd.mapd_manager", always_run),

  PythonProcess("gps_fuser", "openpilot.sunnypilot.selfdrive.locationd.gps_fuser", only_onroad),
]

# BluePilot: portal and route preprocessor processes
if is_bluepilot():
  def _bp_portal_enabled(started, params, CP):
    return params.get_bool("EnableWebRoutesServer")
  def _bp_route_preprocessor_enabled(started, params, CP):
    return params.get_bool("EnableWebRoutesServer") and only_offroad(started, params, CP)
  from openpilot.bluepilot.system.manager.restarting_process import RestartingPythonProcess
  procs += [
    PythonProcess("bp_portal", "bluepilot.backend.bp_portal", _bp_portal_enabled),
    PythonProcess("bp_route_preprocessor", "bluepilot.backend.routes.preprocessor", _bp_route_preprocessor_enabled),
    # Restarting, because cangpsd exits deliberately when the arbiter changes GPS source --
    # process death is how it releases (or is guaranteed not to hold) the publisher before the
    # other source takes over. bp-7.0 spelled this PythonProcess(..., restart_if_crash=True);
    # upstream removed manager's restarter (#38566) and the kwarg with it, so on 7.1 that line
    # is a TypeError at import and manager never starts.
    RestartingPythonProcess("cangpsd", "bluepilot.system.cangpsd", cangpsd, enabled=COMMA_HARDWARE),
  ]

  # BluePilot: JetLink's gadget owner, after models_manager. Onroad and offroad while the link is on: a gadget whose
  # owner exits drops off the bus. Restarted if it dies; selfdrived leaves it out of processNotRunning
  from openpilot.bluepilot import jetlink_adapter
  procs += [
    RestartingPythonProcess(jetlink_adapter.OWNER, jetlink_adapter.__name__, jetlink_adapter.should_run),
  ]
  # End BluePilot

if os.path.exists("../../sunnypilot/sunnylink/uploader.py"):
  procs += [PythonProcess("sunnylink_uploader", "openpilot.sunnypilot.sunnylink.uploader", use_sunnylink_uploader_shim)]

if os.path.exists("../../third_party/copyparty/copyparty-sfx.py"):
  sunnypilot_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
  copyparty_args = [f"-v{Paths.crash_log_root()}:/swaglogs:r"]
  copyparty_args += [f"-v{Paths.log_root()}:/routes:r"]
  copyparty_args += [f"-v{Paths.model_root()}:/models:rw"]
  copyparty_args += [f"-v{sunnypilot_root}:/sunnypilot:rw"]
  copyparty_args += ["-p8080"]
  copyparty_args += ["-z"]
  copyparty_args += ["-q"]
  procs += [NativeProcess("copyparty-sfx", "openpilot/third_party/copyparty", ["./copyparty-sfx.py", *copyparty_args], and_(only_offroad, use_copyparty))]

managed_processes = {p.name: p for p in procs}
