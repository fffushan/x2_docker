"""Small single-frame check: frozen command, exact endpoint, and response errors."""
import tempfile
from pathlib import Path

import numpy as np

from data import JointSeries, ReplayData
from single_frame import run_single_frame


def main():
    with tempfile.TemporaryDirectory() as tmp:
        model = Path(tmp) / "scene.xml"
        model.write_text('''<mujoco><option timestep="0.001" gravity="0 0 0"/>
          <worldbody><body><freejoint/><geom type="sphere" size=".1" mass="1" contype="0" conaffinity="0"/>
            <body pos="0 0 .2"><joint name="a" axis="0 1 0"/>
              <geom type="sphere" size=".05" pos="0 0 .1" mass="1" contype="0" conaffinity="0"/>
            </body></body></worldbody><actuator><motor joint="a" ctrlrange="-100 100"/></actuator></mujoco>''')
        state = JointSeries(["a"], [1., 1.0025], [[.1], [.101]], [[.2], [.3]], [[0], [0]])
        def capture(later_target):
            command = JointSeries(["a"], [.99, 1.001], [[.2], [later_target]],
                                  [[0], [0]], [[0], [0]], [[10], [10]], [[1], [1]])
            return ReplayData({"leg": command}, {"leg": state}, {}, 2.)
        first = run_single_frame(capture(-1), start=1., model_path=model, base_height=1.)
        other = run_single_frame(capture(10), start=1., model_path=model, base_height=1.)
        assert first["joints"] == other["joints"], "later commands must not change the result"
        f = first["frame"]
        assert f["index"] == 0 and f["next_index"] == 1
        assert f["full_physics_steps"] == 2
        assert abs(f["fractional_final_step_s"] - .0005) < 1e-12
        assert abs(f["simulated_interval_s"] - f["recorded_interval_s"]) < 1e-12
        assert first["command_samples"]["leg"]["later_commands_ignored"] == 1
        row = first["joints"][0]
        assert abs(row["recorded_change_position_rad"] - .001) < 1e-7
        assert abs(row["error_position_rad"] - (row["sim_next_position_rad"] - row["recorded_next_position_rad"])) < 1e-12
        assert row["recorded_state_updated"]
        assert np.isfinite(row["sim_next_velocity_rad_s"])
        print("PASS frozen command, exact recorded endpoint, and response difference")


if __name__ == "__main__":
    main()
