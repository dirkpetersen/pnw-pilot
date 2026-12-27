def in_control(sm) -> bool:
  """openpilot is engaged, or MADS keeps the steering after the brake ("steering only": selfdriveState.enabled is False then).
  After a crash of selfdrived this is its last message."""
  return bool(sm["selfdriveState"].enabled or (sm["madsState"].available and sm["madsState"].enabled))
