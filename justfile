# autoware_sim_vehicle: the Autoware side of a simulated car: the profile, the pilot, and each
# car's packages generated from its vehicle spec (deps/sim_vehicle_spec, a submodule).

autoware_setup := env_var_or_default('AUTOWARE_SETUP', '/opt/autoware/1.5.0/setup.bash')

default:
    @just --list

build:
    #!/usr/bin/env bash
    set -e
    source "{{autoware_setup}}"
    colcon build --symlink-install --base-paths autoware_sim_profile autoware_sim_pilot autoware_sim_check cars individual_params sim_vehicle_interfaces deps/sim_vehicle_spec

# Write every car's packages from its spec
generate:
    python3 -m autoware_gen

# Fail when a car's packages are stale, or its pedal maps were measured on other physics
check-generated:
    python3 -m autoware_gen --check

# The generated packages are current, and the unit tests
test: check-generated
    python3 -m pytest -q -m "not perf" test
    cd autoware_sim_check && python3 -m pytest -q -p no:cacheprovider test

# The wall-clock speed checks `just test` leaves out (marked perf; scensim issue 237): run them
# on an idle host
perf:
    python3 -m pytest -q -m perf test

# The tests, ruff F (pyflakes over the repository, deps/ excluded), and the profile's copies of
# autoware_launch's components still derive from upstream's
check: test
    #!/usr/bin/env bash
    set -euo pipefail
    subs=$(git config -f .gitmodules --get-regexp '^submodule\..*\.path$' | awk '{print $2}' | paste -sd, -)
    test -n "$subs"
    ruff check --isolated --select F --extend-exclude "$subs" .
    scripts/sync_control_component.sh --check
    scripts/sync_perception_component.sh --check
    scripts/sync_planning_component.sh --check
    scripts/sync_localization_component.sh --check
    # the 2.0.0 profile's copies, where a 2.0.0 install is at hand (a host setting: its /opt/autoware)
    if [ -n "${AUTOWARE_2_0_0_ROOT:-}" ]; then scripts/sync_release_2.0.0.sh "$AUTOWARE_2_0_0_ROOT" --check; fi
