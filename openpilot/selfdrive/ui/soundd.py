import math
import numpy as np
import time
import wave


from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import Ratekeeper
from openpilot.common.utils import retry
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.selfdrive.ui.lib.in_control import in_control

from openpilot.system import micd
from openpilot.system.jetlink_pnw import adapter as jetlink
from openpilot.common.hardware import HARDWARE

SAMPLE_RATE = 48000
SAMPLE_BUFFER = 4096 # (approx 100ms)
MAX_VOLUME = 1.0
MIN_VOLUME = 0.1
ALERT_RAMP_TIME = 4 # seconds to ramp critical alerts to max volume
ALERT_MAX_TIME = 8 # seconds before critical alerts switch to the max sound

# location2pnw: one-shot police siren chirp, played ONCE when a police report appears <= this far AHEAD
# (mirrors the UI "POLICE AHEAD" banner trigger). Fully isolated from the safety alert sounds: it ONLY
# plays when no AudibleAlert is active, so it can never delay or mask a warning/disengage. A failed siren
# load just disables the chirp; soundd still starts (alert sounds are essential).
SIREN_ENABLED = False  # driver req 2026-07-01: police siren OFF (keep the visual banner only). Flip to True to restore.
SIREN_FILE = "police_siren.wav"
SIREN_VOLUME = 0.7
POLICE_NEAR_MI = 0.5
POLICE_CHECK_S = 0.5   # how often soundd polls the police mem param
# jlswitch2pnw: a short falling two-tone when Jetlink's big model is lost, once per loss. Isolated like the siren
LOST_FILE = "big_model_lost.wav"
LOST_CHECK_S = 0.2
LOST_OLD_S = 3.0       # later than this it is not played any more
SELFDRIVE_STATE_TIMEOUT = 5 # 5 seconds
FILTER_DT = 1. / (micd.SAMPLE_RATE / micd.FFT_SAMPLES)

AMBIENT_DB = 22 # DB where MIN_VOLUME is applied
DB_SCALE = 30 # AMBIENT_DB + DB_SCALE is where MAX_VOLUME is applied

VOLUME_BASE = 20
if HARDWARE.get_device_type() == "tizi":
  AMBIENT_DB = 30
  VOLUME_BASE = 10

AudibleAlert = log.SelfdriveState.AudibleAlert
# internal sound keys, not AudibleAlerts
CRITICAL_MAX = -1
DM_CRITICAL_MAX = -2


sound_list: dict[int, tuple[str, int | None, float]] = {
  # AudibleAlert, file name, play count (none for infinite)
  AudibleAlert.engage: ("engage.wav", 1, MAX_VOLUME),
  AudibleAlert.disengage: ("disengage.wav", 1, MAX_VOLUME),
  AudibleAlert.refuse: ("refuse.wav", 1, MAX_VOLUME),

  AudibleAlert.prompt: ("warning.wav", 1, MAX_VOLUME),
  AudibleAlert.promptRepeat: ("warning.wav", None, MAX_VOLUME),
  AudibleAlert.promptDistracted: ("dm_warning.wav", None, MAX_VOLUME),

  AudibleAlert.preAlert: ("pre_alert.wav", 1, MAX_VOLUME),

  AudibleAlert.warningSoft: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateSystem: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateUser: ("dm_critical.wav", None, MAX_VOLUME),
  CRITICAL_MAX: ("critical_max.wav", None, MAX_VOLUME),
  DM_CRITICAL_MAX: ("dm_critical_max.wav", None, MAX_VOLUME),
}

# critical alerts ramp up in volume, then switch to their max sound
critical_max_sounds = {
  AudibleAlert.warningSoft: CRITICAL_MAX,
  AudibleAlert.warningImmediateSystem: CRITICAL_MAX,
  AudibleAlert.warningImmediateUser: DM_CRITICAL_MAX,
}

def check_selfdrive_timeout_alert(sm):
  ss_missing = time.monotonic() - sm.recv_time['selfdriveState']

  if ss_missing > SELFDRIVE_STATE_TIMEOUT:
    if in_control(sm) and (ss_missing - SELFDRIVE_STATE_TIMEOUT) < 10:
      return True

  return False


class Soundd:
  def __init__(self):
    self.load_sounds()

    self.current_alert = AudibleAlert.none
    self.current_sound = AudibleAlert.none
    self.current_volume = MIN_VOLUME
    self.current_sound_frame = 0

    self.ramp_start_volume = MIN_VOLUME
    self.ramp_start_time = 0.

    self.selfdrive_timeout_alert = False
    self.pending_stop = False

    self.spl_filter_weighted = FirstOrderFilter(0, 2.5, FILTER_DT, initialized=False)

    # police siren (isolated, one-shot) — load guarded so a missing/bad file can't stop soundd starting
    self.siren_sound = None
    self.siren_frame = None          # None = idle; int = playback position
    self.siren_uuid = None           # last police report we chirped for (one chirp per report)
    self.siren_near = False          # were we within range last check (handles uuid=None re-trigger)
    self.last_police_check = 0.0
    try:
      self.mem = Params("/dev/shm/params")
    except Exception:
      cloudlog.exception("soundd: no /dev/shm params, no police siren")
      self.mem = None
    try:
      with wave.open(BASEDIR + "/openpilot/selfdrive/assets/sounds/" + SIREN_FILE, 'r') as wf:
        assert wf.getnchannels() == 1 and wf.getsampwidth() == 2 and wf.getframerate() == SAMPLE_RATE
        self.siren_sound = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / (2**16/2)
    except Exception:
      cloudlog.exception("soundd: police siren load failed (chirp disabled)")

    self.tone_sound: np.ndarray | None = None
    self.tone_frame: int | None = None   # None = idle; int = playback position
    self.tone_id = 0                     # the last loss it was played for, or that was too old
    self.last_lost_check = 0.0
    try:
      self.params = Params()   # before the sound: without it there is no tone
      with wave.open(BASEDIR + "/openpilot/selfdrive/assets/sounds/" + LOST_FILE, 'r') as wf:
        assert wf.getnchannels() == 1 and wf.getsampwidth() == 2 and wf.getframerate() == SAMPLE_RATE
        self.tone_sound = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / (2**16/2)
    except Exception:
      cloudlog.exception("soundd: the tone for the lost big model cannot be loaded, it will not play")

  def update_tone(self):
    """jlswitch2pnw. Never raises. While an openpilot sound is active: nothing starts, and a tone that plays is over."""
    if self.tone_sound is None:
      return
    try:
      if self.current_alert != AudibleAlert.none:
        self.tone_frame = None
        return
      now = time.monotonic()
      if now - self.last_lost_check < LOST_CHECK_S:
        return
      self.last_lost_check = now
      lost = jetlink.lost() if jetlink.enabled(self.params) else None
      age = time.monotonic_ns() - lost if lost is not None else -1   # after lost(): the file can come between two reads of the clock
      if age >= 0 and lost != self.tone_id:
        self.tone_id = lost
        if age <= LOST_OLD_S * 1e9:
          self.tone_frame = 0
    except Exception:
      self.tone_sound = self.tone_frame = None
      cloudlog.exception("soundd: no more tone for a lost big model")

  def get_tone_data(self, ret):
    """On the PortAudio thread, where an exception stops ALL sounds. The attributes are read once: update_tone() may change them any time."""
    try:
      sound, frame = self.tone_sound, self.tone_frame
      if sound is not None and frame is not None:
        part = sound[frame:frame + len(ret)]
        ret[:len(part)] = part
        if self.tone_frame == frame:
          self.tone_frame = frame + len(ret) if frame + len(ret) < len(sound) else None
    except Exception:
      self.tone_sound = self.tone_frame = None
      ret[:] = 0
      cloudlog.exception("soundd: no more tone for a lost big model")

  def load_sounds(self):
    self.loaded_sounds: dict[int, np.ndarray] = {}

    # Load all sounds
    for sound in sound_list:
      filename, _, _ = sound_list[sound]

      with wave.open(BASEDIR + "/openpilot/selfdrive/assets/sounds/" + filename, 'r') as wavefile:
        assert wavefile.getnchannels() == 1
        assert wavefile.getsampwidth() == 2
        assert wavefile.getframerate() == SAMPLE_RATE

        length = wavefile.getnframes()
        self.loaded_sounds[sound] = np.frombuffer(wavefile.readframes(length), dtype=np.int16).astype(np.float32) / (2**16/2)

  def get_sound_data(self, frames): # get "frames" worth of data from the current alert sound, looping when required

    ret = np.zeros(frames, dtype=np.float32)

    if self.current_alert != AudibleAlert.none:
      num_loops = sound_list[self.current_alert][1]
      sound_data = self.loaded_sounds[self.current_sound]
      written_frames = 0

      current_sound_frame = self.current_sound_frame % len(sound_data)
      loops = self.current_sound_frame // len(sound_data)

      while written_frames < frames and (num_loops is None or loops < num_loops):
        available_frames = sound_data.shape[0] - current_sound_frame
        frames_to_write = min(available_frames, frames - written_frames)
        ret[written_frames:written_frames+frames_to_write] = sound_data[current_sound_frame:current_sound_frame+frames_to_write]
        written_frames += frames_to_write
        self.current_sound_frame += frames_to_write
        current_sound_frame = self.current_sound_frame % len(sound_data)
        loops = self.current_sound_frame // len(sound_data)
        if self.pending_stop and current_sound_frame == 0:
          self.current_alert = AudibleAlert.none
          self.pending_stop = False
          break
    elif self.siren_sound is not None and self.siren_frame is not None:
      # No safety alert active -> play the one-shot police siren at its own fixed volume. Isolated: this
      # branch is unreachable while any AudibleAlert is sounding, so it can never delay/mask a warning.
      # SNAPSHOT siren_frame to a LOCAL first (this runs on the PortAudio callback thread while soundd_thread
      # may re-arm siren_frame=0): reading the attribute multiple times could make a malformed slice ->
      # ValueError -> crash the callback -> halt ALL audio incl. safety alerts. (The alert path above
      # snapshots current_sound_frame for the same reason.)
      frame = self.siren_frame
      if frame is not None and frame < len(self.siren_sound):
        n = min(frames, len(self.siren_sound) - frame)
        ret[:n] = self.siren_sound[frame:frame + n]
        if self.siren_frame == frame:          # only advance if soundd_thread didn't re-arm mid-callback
          self.siren_frame = None if frame + n >= len(self.siren_sound) else frame + n
        return ret * SIREN_VOLUME
    else:
      self.get_tone_data(ret)

    return ret * self.current_volume

  def callback(self, data_out: np.ndarray, frames: int, time, status) -> None:
    if status:
      cloudlog.warning(f"soundd stream over/underflow: {status}")
    data_out[:frames, 0] = self.get_sound_data(frames)

  def update_alert(self, new_alert):
    current_alert_played_once = self.current_alert == AudibleAlert.none or self.current_sound_frame >= len(self.loaded_sounds[self.current_sound])
    # let looping sounds finish the current loop instead of cutting off mid tone
    if new_alert == AudibleAlert.none and self.current_alert != AudibleAlert.none and sound_list[self.current_alert][1] is None:
      if current_alert_played_once:
        self.pending_stop = True
      else:
        self.current_alert = AudibleAlert.none
        self.current_sound_frame = 0
      return
    self.pending_stop = False
    if self.current_alert != new_alert and (new_alert != AudibleAlert.none or current_alert_played_once):
      if new_alert in critical_max_sounds:
        self.ramp_start_volume = self.current_volume
        self.ramp_start_time = time.monotonic()
      self.current_alert = new_alert
      self.current_sound = new_alert
      self.current_sound_frame = 0

  def get_audible_alert(self, sm):
    if sm.updated['selfdriveState']:
      new_alert = sm['selfdriveState'].alertSound.raw
      self.update_alert(new_alert)
    elif check_selfdrive_timeout_alert(sm):
      self.update_alert(AudibleAlert.warningImmediateSystem)
      self.selfdrive_timeout_alert = True
    elif self.selfdrive_timeout_alert:
      self.update_alert(AudibleAlert.none)
      self.selfdrive_timeout_alert = False

  def calculate_volume(self, weighted_db):
    volume = ((weighted_db - AMBIENT_DB) / DB_SCALE) * (MAX_VOLUME - MIN_VOLUME) + MIN_VOLUME
    return math.pow(VOLUME_BASE, (np.clip(volume, MIN_VOLUME, MAX_VOLUME) - 1))

  @retry(attempts=10, delay=3)
  def get_stream(self, sd):
    # reload sounddevice to reinitialize portaudio
    sd._terminate()
    sd._initialize()
    return sd.OutputStream(channels=1, samplerate=SAMPLE_RATE, callback=self.callback, blocksize=SAMPLE_BUFFER)

  def soundd_thread(self):
    # sounddevice must be imported after forking processes
    import sounddevice as sd
    micd.patch_sounddevice(sd)

    sm = messaging.SubMaster(['selfdriveState', 'madsState', 'soundPressure'])

    with self.get_stream(sd) as stream:
      rk = Ratekeeper(20)

      cloudlog.info(f"soundd stream started: {stream.samplerate=} {stream.channels=} {stream.dtype=} {stream.device=}, {stream.blocksize=}")
      while True:
        sm.update(0)

        # freeze volume during alerts to avoid mic feedback increasing volume
        if sm.updated['soundPressure']:
          self.spl_filter_weighted.update(sm["soundPressure"].soundPressureWeightedDb)
          if self.current_alert == AudibleAlert.none:
            self.current_volume = self.calculate_volume(float(self.spl_filter_weighted.x))

        self.get_audible_alert(sm)

        if self.current_alert in critical_max_sounds:
          elapsed = time.monotonic() - self.ramp_start_time
          ramp_vol = float(np.interp(elapsed, [0, ALERT_RAMP_TIME], [self.ramp_start_volume, MAX_VOLUME]))
          self.current_volume = max(self.current_volume, ramp_vol)
          max_sound = critical_max_sounds[self.current_alert]
          if elapsed >= ALERT_MAX_TIME and self.current_sound != max_sound:
            self.current_sound = max_sound
            self.current_sound_frame = 0
        # police siren: arm one chirp per new report that's <= POLICE_NEAR_MI ahead (mirrors the UI banner).
        # Reading a /dev/shm mem param; fully guarded so it can never disrupt the alert audio path.
        if SIREN_ENABLED and self.mem is not None and self.siren_sound is not None:
          now = time.monotonic()
          if now - self.last_police_check > POLICE_CHECK_S:
            self.last_police_check = now
            try:
              ls = self.mem.get("LocationServices", return_default=True)
              p = ls.get("police", {}) if isinstance(ls, dict) else {}
              pd = p.get("dist_mi")
              # policeretain2pnw: never chirp for a RETAINED report -- one we are showing only
              # because we saw it in an earlier poll, after it left the aggregator feed. Those are
              # displayed (amber, unconfirmed) but are not evidence anybody still sees police there,
              # and without this every spot we have ever driven past police would chirp again for
              # the 45 min retention window. The banner still shows; only the siren is suppressed.
              near = (p.get("state") == "alert" and pd is not None and pd <= POLICE_NEAR_MI
                      and not p.get("retained"))
              if near:
                uuid = p.get("uuid")
                if not self.siren_near or uuid != self.siren_uuid:   # new appearance or new report -> chirp
                  self.siren_frame = 0
                  self.siren_uuid = uuid
              self.siren_near = near
            except Exception:
              cloudlog.exception("soundd: the police siren stops, LocationServices cannot be read")
              self.mem = None   # not siren_sound: the audio callback, another thread, may be reading that

        self.update_tone()   # after get_audible_alert(): a new alert goes first

        rk.keep_time()

        assert stream.active


def main():
  s = Soundd()
  s.soundd_thread()


if __name__ == "__main__":
  main()
