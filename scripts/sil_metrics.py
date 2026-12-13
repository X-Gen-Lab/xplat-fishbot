"""Numerical limits shared by the SIL run and the receipt reader."""
from layout import require


def check_metrics(name, case, result):
    position = result["peak_position_error_m"]
    if name == "slip":
        require(position > .005, "slip did not separate truth and odometry")
    elif "latch" not in case:
        require(position < .035 and result["peak_yaw_error_rad"] < .08, f"{name}: pose error")
    if name == "straight":
        require(max(result["encoder_mae_mps"], result["steady_mae_mps"]) <= .0103133 and
                result["settling_s"] <= 2.8 and result["overshoot_mps"] <= .0103133,
                f"straight: step metrics {result}")
