# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Lie++ is a header-only, Eigen-based C++17 library of Lie groups for robotics (aau-cns, Univ. of
Klagenfurt). It is the group backbone of the RA-L 2025 paper "Equivariant IMU Preintegration With
Biases: A Galilean Group Approach" (Gal(3) and its tangent group Gal3TG) and of MSCEqF. The repo
contains only the group classes and their unit tests; the preintegration/filter code of the paper
is not included (see MSCEqF for filter usage).

## Architecture

```
include/groups/SO3.hpp   SO(3) (quaternion + matrix), wedge/vee, exp/log, left/right Jacobians, Gamma2
include/groups/SEn3.hpp  SE_n(3) (SE3d = n=1, SE23d = n=2 extended pose)
include/groups/Gal3.hpp  Galilean group Gal(3): (R, v, p, s), 5x5 matrix [[R v p],[0 1 s],[0 0 1]],
                         10-vector algebra (w, v, p, s), exp/log, Adjoint, Jacobians
include/groups/SOT3.hpp  SO(3) x scale
include/groups/SDB.hpp   semi-direct bias group (template over a group)
include/groups/TG.hpp    Tangent group; SEn3TG / Gal3TG (IMU-bias symmetry groups)
include/groups/In.hpp    intrinsic camera group
include/utils/tools.hpp  random helpers
tests/                   gtest typed tests (float and double instantiations, 1000 random trials each)
```

Conventions: `Gal3::exp(u)` with u = (w, v, p, s); `X.v()` = first isometry (velocity column),
`X.p()` = second (position column), `X.s()` = time. Composition `X*Y` includes the `v*s` coupling.

## Build / test

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DLIEPLUSPLUS_TESTS=ON   # fetches Eigen 3.4.0 (gitlab) + googletest 1.12.1
cmake --build build --target lieplusplus_tests
./build/lieplusplus_tests                     # what CI runs
./build/lieplusplus_tests --gtest_filter='Gal3*'
```

Release flags include `-O3 -flto -march=native`; Debug adds `-Werror` and UBSan. Tests are
seeded with `srand(time)`, so the float instantiations of `SO3Constructors`, `SOT3Constructors`
and `*TG*.TestExpLog` occasionally fail the 1e-4 tolerance (~1 in 3 runs); double ones never did.

## Docker (replication)

- `Dockerfile` (root, ubuntu:22.04): builds the gtest suite as CI does and
  `docker/demo/gal3_preintegration_demo.cpp` (replication code, not upstream).
- `docker/demo/run_demo.bash` (default CMD): (a) full suite x20 repeats, reported; (b) suite
  without the 4 known-flaky float tests x20, gated; (c) the Gal(3) preintegration demo: synthetic
  biased IMU on an analytic fast-rotating trajectory, `X_j = exp(dT G) X_i prod exp(dt U_k)`,
  checked against analytic GT / fine RK4, compared with Forster-style discrete preintegration,
  first-order bias update via finite-difference Jacobian. Prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/aau-cns__lie-plusplus:demo .
docker run --rm --name osrr_lieplusplus osrr/aau-cns__lie-plusplus:demo   # -e DEMO_TEST_REPEATS=N
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/aau-cns__lie-plusplus:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/aau-cns__lie-plusplus:demo osrr/aau-cns__lie-plusplus:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
