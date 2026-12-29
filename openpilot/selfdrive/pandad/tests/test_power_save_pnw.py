"""ignwake3pnw: after a drive the panda must still hear bus 1 in power save, the Raven's ignition frame 0x348 comes only there.

Runs pandad's own block of send_panda_states against the panda's own C code (cut out of the sources, hardware access is faked)."""
import re
import subprocess

import pytest

from openpilot.common.basedir import BASEDIR

PANDAD = f"{BASEDIR}/openpilot/selfdrive/pandad/pandad.cc"
BOARD = f"{BASEDIR}/panda/board"

HARNESS = r"""
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define PANDA_CAN_CNT 3
#define HEALTH_FLAG_POWER_SAVE_ENABLED 1U
#define LOGW(...) (printf("W "), printf(__VA_ARGS__), printf("\n"))
#define LOGE(...) (printf("E "), printf(__VA_ARGS__), printf("\n"))
namespace cereal {
struct CarParams { enum SafetyModel { SILENT = 0, NO_OUTPUT = 19 }; };
struct PandaState { enum PandaType { BLACK_PANDA = 3, TRES = 9 }; enum HarnessStatus { NORMAL = 1, FLIPPED = 2 }; };
}
struct health_t { uint8_t safety_mode_pkt; uint32_t flags_pkt; uint8_t car_harness_status_pkt; };
struct can_health_t { uint32_t total_rx_cnt; };

// ---- panda: its own functions, fake hardware ----
enum { SAFETY_SILENT = 0, SAFETY_ELM327 = 3, SAFETY_ALLOUTPUT = 17, SAFETY_NOOUTPUT = 19, SAFETY_TESLA_LEGACY = 35 };
enum { HARNESS_STATUS_NC, HARNESS_STATUS_NORMAL, HARNESS_STATUS_FLIPPED };
enum { CAN_MODE_NORMAL, CAN_MODE_OBD_CAN2 };
struct { int status = HARNESS_STATUS_NORMAL; } harness;
int cans[3] = {0, 1, 2};
bool irq[3] = {true, true, true}, xcvr[5] = {true, true, true, true, true};
void llcan_irq_disable(int c) { irq[c] = false; }
void llcan_irq_enable(int c) { irq[c] = true; }
#define print(...)
#define puth(...)
#define set_gpio_pullup(...)
#define set_gpio_mode(...)
#define set_gpio_alternate(...)
#define assert_fatal(...)
#define black_enable_can_transceiver set_xcvr
void set_xcvr(uint8_t t, bool on) { xcvr[t] = on; }
@SET_CAN_MODE@
struct { void (*enable_can_transceiver)(uint8_t, bool); void (*set_can_mode)(uint8_t); void set_ir_power(uint8_t) {} }
  board_red = {set_xcvr, red_set_can_mode}, board_black = {set_xcvr, black_set_can_mode}, *current_board = &board_red;
#define BOARD_SYS_SYS_H
@POWER_SAVING@

uint32_t faults = 0, safety_tx_blocked, safety_rx_invalid, heartbeat_counter, heartbeat_tick_counter;
bool heartbeat_lost, can_silent;
#define PERMANENT_FAULTS 2U
struct { uint16_t current_safety_mode = SAFETY_SILENT; } safety_setup;
int set_safety_hooks(uint16_t mode, uint16_t) { safety_setup.current_safety_mode = mode; return 0; }
void safety_heartbeat(bool, bool) {}
void mpu_safety_open() {}
void mpu_safety_close() {}
void set_intercept_relay(bool, bool) {}
#define CANIF_FROM_CAN_NUM(n) (n)
void can_clear_send(int, int) {}
void can_init_all() { for (int c : cans) llcan_irq_enable(c); }  // see test_can_init_enables_the_interrupts
@SAFETY_MODE@
struct Req { uint16_t param1; };

struct Panda {
  int no_output = 0, power_save_requests = 0;
  void set_safety_model(int mode) { no_output += mode == SAFETY_NOOUTPUT; set_safety_mode(mode, 0U); }
  void set_power_saving(bool on) {
    power_save_requests++;
    Req r = {on}, *req = &r;
    @E7@
  }
};

// ---- pandad ----
@CHECK_POWER_SAVE@
void tick(Panda *panda, bool ignition_local, bool is_onroad) {
  const health_t health = {(uint8_t)safety_setup.current_safety_mode, power_save_enabled ? HEALTH_FLAG_POWER_SAVE_ENABLED : 0U, 1};
  @PANDAD@
}

// argv: board, harness status, permanent fault, then "mode,power_save,ignition,onroad" (mode -1: as it is) with one tick each
int main(int argc, char **argv) {
  if (!strcmp(argv[1], "watch")) {  // hw_type, harness status, then ticks:power_save:rx0:rx1:rx2 (steps per tick)
    PowerSaveWatch w;
    std::array<can_health_t, 3> can{};
    for (int i = 4; i < argc; i++) {
      int n, ps, d[3];
      sscanf(argv[i], "%d:%d:%d:%d:%d", &n, &ps, &d[0], &d[1], &d[2]);
      while (n--) {
        for (int j = 0; j < 3; j++) can[j].total_rx_cnt += d[j];
        check_power_save(w, 0, (cereal::PandaState::PandaType)atoi(argv[2]), {19, (uint32_t)ps, (uint8_t)atoi(argv[3])}, can);
      }
    }
    return 0;
  }
  if (!strcmp(argv[1], "black")) current_board = &board_black;
  harness.status = atoi(argv[2]);
  faults = atoi(argv[3]) ? PERMANENT_FAULTS : 0U;
  Panda p;
  for (int i = 4; i < argc; i++) {
    int mode, ps, ign, onroad;
    sscanf(argv[i], "%d,%d,%d,%d", &mode, &ps, &ign, &onroad);
    if (mode >= 0) { set_safety_mode(mode, 0U); set_power_save_state(ps); }
    p = {};
    tick(&p, ign, onroad);
    const bool bus1 = irq[1] && xcvr[harness.status == HARNESS_STATUS_FLIPPED ? 4 : 2];
    printf("%d %d %d %d %d\n", safety_setup.current_safety_mode, power_save_enabled, bus1, p.no_output, p.power_save_requests);
  }
}
"""

SILENT, ELM327, NO_OUTPUT, TESLA = 0, 3, 19, 35


def read(path):
  with open(path) as f:
    return f.read()


def func(path, signature):
  src = read(path)
  assert src.count(signature + " {\n") == 1, f"{signature} in {path}"
  body = src[src.index(signature + " {\n"):]
  return body[:body.index("\n}\n") + 3]


def between(src, start, end):
  assert src.count(start) == 1, start
  src = src[src.index(start):]
  return src[:src.index(end)]


@pytest.fixture(scope="module")
def sim(tmp_path_factory):
  pandad = read(PANDAD)
  parts = {
    "SET_CAN_MODE": func(f"{BOARD}/boards/black.h", "static void black_set_can_mode(uint8_t mode)") +
                    func(f"{BOARD}/boards/red.h", "static void red_set_can_mode(uint8_t mode)").replace("current_board->enable_can_transceiver", "set_xcvr"),
    "POWER_SAVING": read(f"{BOARD}/sys/power_saving.h").replace('#include "board/sys/sys.h"', ""),
    "SAFETY_MODE": func(f"{BOARD}/main.c", "bool is_car_safety_mode(uint16_t mode)") +
                   func(f"{BOARD}/main.c", "void set_safety_mode(uint16_t mode, uint16_t param)"),
    "E7": between(read(f"{BOARD}/main_comms.h"), "    case 0xe7:\n", "break;").replace("case 0xe7:", ""),
    "CHECK_POWER_SAVE": between(pandad, "struct PowerSaveWatch {", "std::optional<bool> send_panda_states("),
    "PANDAD": between(pandad, "    // Make sure CAN buses are live", "    check_power_save("),
  }
  src = HARNESS
  for k, v in parts.items():
    src = src.replace(f"@{k}@", v)
  d = tmp_path_factory.mktemp("power_save")
  (d / "main.cc").write_text(src)
  subprocess.run(["g++", "-std=c++20", "-Wno-write-strings", str(d / "main.cc"), "-o", str(d / "main")], check=True)
  return lambda *args: subprocess.run([str(d / "main"), *map(str, args)], check=True, capture_output=True, text=True).stdout.splitlines()


@pytest.fixture(params=[(b, h) for b in ("red", "black") for h in (1, 2)], ids=lambda p: f"{p[0]}-{'normal' if p[1] == 1 else 'flipped'}")
def run(sim, request):
  """One tuple per tick: safety mode, power save, bus 1 is heard, NO_OUTPUT requests, power save requests. red: also the tres."""
  return lambda *ticks, fault=0: [tuple(map(int, line.split())) for line in sim(*request.param, fault, *ticks)]


def test_after_a_drive_bus_1_is_heard(run):
  """teslaLegacy: power save is refused, NO_OUTPUT, power save. Then quiet, no request in each tick."""
  assert run(f"{TESLA},0,0,1", *["-1,0,0,0"] * 5) == [
    (NO_OUTPUT, 0, 1, 1, 1),
    (NO_OUTPUT, 1, 1, 1, 1),
    *[(NO_OUTPUT, 1, 1, 0, 0)] * 4]


@pytest.mark.parametrize("mode, power_save", [(SILENT, 0), (SILENT, 1), (NO_OUTPUT, 0), (ELM327, 0)])
def test_boot_and_short_ignition_bus_1_is_heard(run, mode, power_save):
  """SILENT with power save on is a panda that lost its heartbeat: bus 1 is deaf until pandad comes."""
  ticks = run(f"{mode},{power_save},0,0", *["-1,0,0,0"] * 4)
  assert all(t[:3] == (NO_OUTPUT, 1, 1) for t in ticks)
  assert all(t[3:] == (0, 0) for t in ticks[1:])


def test_nothing_new_with_ignition_on(run):
  """In a drive nothing is sent, also not when power save is still on at the start."""
  assert run(f"{TESLA},0,1,1") == [(TESLA, 0, 1, 0, 0)]
  assert run(f"{TESLA},1,1,1") == [(TESLA, 0, 1, 0, 1)]
  assert run(f"{NO_OUTPUT},1,1,1") == [(NO_OUTPUT, 0, 1, 0, 1)]
  assert run(f"{NO_OUTPUT},1,1,0") == [(NO_OUTPUT, 0, 1, 0, 1)]
  assert run(f"{NO_OUTPUT},0,1,0") == [(NO_OUTPUT, 0, 1, 0, 0)]


def test_permanent_fault_stays_silent(run):
  """The panda never leaves SILENT then, and pandad asks in each tick, as before."""
  assert run(f"{TESLA},0,0,0", *["-1,0,0,0"] * 3, fault=1)[1:] == [(SILENT, 1, 1, 2, 0)] * 3


@pytest.mark.parametrize("driver, signature", [("stm32h7/llfdcan.h", "bool llcan_init(FDCAN_GlobalTypeDef *FDCANx)"),
                                               ("stm32f4/llbxcan.h", "bool llcan_init(CAN_TypeDef *CANx)")])
def test_can_init_enables_the_interrupts(driver, signature):
  """What the fake can_init_all() above does, on both chips."""
  assert func(f"{BOARD}/{driver}", signature).count("llcan_irq_enable(") == 1
  init = func(f"{BOARD}/drivers/can_common.h", "void can_init_all(void)")
  assert "i < PANDA_CAN_CNT" in init and "can_init(i)" in init


TRES, BLACK = 9, 3


def test_power_save_change_is_logged(sim):
  assert sim("watch", TRES, 1, "3:0:1:1:1", "3:1:1:0:1", "1:0:1:0:1") == [
    "W panda 0: power save 0, safety mode 19, rx counts 1 1 1",
    "W panda 0: power save 1, safety mode 19, rx counts 4 3 4",
    "W panda 0: power save 0, safety mode 19, rx counts 7 3 7"]


@pytest.mark.parametrize("hw, harness, ticks, errors", [
  (TRES, 1, ["601:1:1:0:0", "5000:1:1:0:0"], 1),                                  # deaf, once in the period
  (TRES, 1, ["600:1:1:0:0"], 0),                                                  # the first tick only starts it
  (TRES, 1, ["700:1:1:0:0", "1:0:1:0:0", "601:1:1:0:0"], 2),                      # the next period
  (TRES, 2, ["700:1:0:0:1"], 1),                                                  # flipped: core 2 is bus 0
  (TRES, 2, ["700:1:1:0:0"], 0),
  (TRES, 1, ["5000:1:1:0:1"], 0),                                                 # well
  (TRES, 1, ["5000:1:0:0:0"], 0),                                                 # the car sleeps
  (TRES, 1, ["5000:0:1:0:0"], 0),                                                 # not in power save
  (TRES, 1, ["500:1:1:0:0", "1:1:1:0:1", "500:1:1:0:0"], 0),
  (BLACK, 1, ["5000:1:1:0:0"], 0),                                                # its bus 2 is off in power save
])
def test_deaf_in_power_save_is_an_error(sim, hw, harness, ticks, errors):
  out = [x for x in sim("watch", hw, harness, *ticks) if x.startswith("E ")]
  assert len(out) == errors and all("deaf in power save" in x for x in out)


def test_pandad_calls_the_check():
  assert re.search(r"check_power_save\(power_save_watch\[i\], i, panda->hw_type, health, pandaCanStates\[i\]\);", read(PANDAD))
