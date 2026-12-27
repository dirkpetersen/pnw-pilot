import openpilot.common.realtime as realtime


def test_a_refused_core_is_logged_and_does_not_stop_the_process(mocker):
  # power save takes cores 4 to 7 offline: a process that starts then must run on another core, not die
  mocker.patch.object(realtime.os, "sched_setaffinity", side_effect=OSError(22, "Invalid argument"))
  mocker.patch.object(realtime, "PC", False)
  log = mocker.patch.object(realtime, "cloudlog")
  realtime.set_core_affinity([5])
  assert log.exception.call_count == 1
