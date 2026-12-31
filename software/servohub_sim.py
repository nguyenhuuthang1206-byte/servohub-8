"""ServoHub-8 Robotics Kinematics & Stall-Protection Unit Tests."""
import math


def smoothstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def simulate_move(start_deg: float, target_deg: float, steps: int = 20):
    return [start_deg + (target_deg - start_deg) * smoothstep(i / steps) for i in range(steps + 1)]


def check_stall_cutoff(currents_ma: list[float], limit_ma: float = 2600.0) -> tuple[bool, int]:
    for idx, c in enumerate(currents_ma):
        if c > limit_ma:
            return True, idx
    return False, -1


def run_tests():
    traj = simulate_move(30.0, 150.0, 20)
    assert abs(traj[0] - 30.0) < 1e-6 and abs(traj[-1] - 150.0) < 1e-6
    assert abs(traj[10] - 90.0) < 1e-6
    assert all(traj[i] <= traj[i + 1] for i in range(len(traj) - 1))

    tripped, idx = check_stall_cutoff([350.0, 820.0, 1450.0, 2850.0, 2900.0])
    assert tripped and idx == 3

    ok, idx2 = check_stall_cutoff([350.0, 1100.0, 1950.0, 2100.0])
    assert not ok and idx2 == -1
    print("SERVOHUB_TESTS_PASS: scurve_ok=True stall_trip_idx=3")


if __name__ == "__main__":
    run_tests()
