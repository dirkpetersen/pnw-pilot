@0xdef1a7c04c4e2b13;

# port0113: the place in the message of the fork's fields that 0.11.1 had in opendbc's car.capnp CarState (pin 87cd781b).
# Not a message of its own: migration.py reads the bytes of an old carState Event through it. The pad fields only make the offsets.
# test_migration_pnw.py compares it with a log of the car.
struct OldEvent {
  logMonoTime @0 :UInt64;
  carState @1 :OldCarState;
}

struct OldCarState {
  pad0 @0 :UInt64;
  pad1 @1 :UInt64;
  pad2 @2 :UInt64;
  pad3 @3 :UInt64;
  pad4 @4 :UInt64;
  pad5 @5 :UInt64;
  pad6 @6 :UInt64;
  pad7 @7 :UInt64;
  pad8 @8 :UInt64;
  pad9 @9 :UInt64;
  teslaAutopilot @10 :UInt16;
  errors @11 :AnyPointer;
  wheelSpeeds @12 :AnyPointer;
  cruiseState @13 :OldCruiseState;
}

struct OldCruiseState {
  flags @0 :UInt16;
  speedClusterUnit @1 :UInt16;
  speed @2 :Float32;
  speedOffset @3 :Float32;
  speedCluster @4 :Float32;
  speedLimitSign @5 :Float32;
  speedLimitSignStatus @6 :UInt16;
}
