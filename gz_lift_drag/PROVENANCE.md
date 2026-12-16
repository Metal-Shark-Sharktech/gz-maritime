`src/LiftDrag.cc` and `src/LiftDrag.hh` are vendored from gz-sim:

    https://github.com/gazebosim/gz-sim
    tag gz-sim10_10.5.0, path src/systems/lift_drag/

They were vendored verbatim in the commit that adds them, so `git log -p src/`
shows our delta and nothing else. To see it against a newer upstream:

    curl -sSL https://raw.githubusercontent.com/gazebosim/gz-sim/<newtag>/src/systems/lift_drag/LiftDrag.cc \
      | diff -u - src/LiftDrag.cc

## The delta

1. **The world's ocean current.** The plugin keeps an `OceanCurrentSampler`,
   synced every `PreUpdate`, asks it at the center of pressure and takes the
   inflow relative to that water. Without an `OceanCurrentfield` recipe the
   current is zero and the inflow is the foil's own velocity.
2. **No air wind.** Upstream subtracts the velocity of gz-sim's wind entity,
   which `gz_wind` sets to the air wind. On a foil in the water that is a
   flow that is not there: a rudder at rest in a 5 kn wind gets lift from a
   water flow of about 2.6 m/s. The wind entity is not read.
3. **The leaf namespace** `systems` → `maritime`, so the registered alias
   `gz::sim::maritime::LiftDrag` does not collide with gz-sim's own when both
   libraries are on `GZ_SIM_SYSTEM_PLUGIN_PATH`.
4. **The destructor is defined in `LiftDrag.cc`**, where `LiftDragPrivate` is
   complete, so a test can build the system on its own.

The plugin is for water foils only; a wing or a sail keeps gz-sim's
`gz-sim-lift-drag-system`. This package is a fork until upstream has a current
component and a LiftDrag that reads it for a foil in the water.
