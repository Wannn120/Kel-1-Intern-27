from dataclasses import dataclass

from usv.types import MissionDecision


@dataclass(frozen=True)
class ActuatorCommand:
    steering_pwm: int
    throttle_pwm: int


class AdaptiveController:
    def __init__(self, config: dict):
        self.control = config["control"]
        self.speed = config["speed"]
        self.previous_error = 0.0
        self.previous_steer = float(self.control["steering_pwm_center"])
        self.previous_throttle = float(self.control["throttle_pwm_stop"])

    def compute(self, decision: MissionDecision, detections, frame_shape, dt: float) -> ActuatorCommand:
        dt = max(0.01, min(dt, 0.25))
        center = self.control["center_x"] * frame_shape[1] / self.control["frame_width"]
        if decision.stop:
            error = 0.0
        elif decision.target_x is None:
            # Heading-hold states intentionally have no visual target but still
            # need a bounded steering bias (for example while passing bk).
            error = decision.steer_bias
        else:
            error = (decision.target_x - center) / max(center, 1.0) + decision.steer_bias
        derivative = (error - self.previous_error) / dt
        delta = self.control["kp"] * error + self.control["kd"] * derivative
        if self.control["steering_inverted"]:
            delta = -delta
        half_span = max(
            1.0,
            (self.control["steering_pwm_max"] - self.control["steering_pwm_min"]) / 2.0,
        )
        steer = self.control["steering_pwm_center"] + half_span * delta
        steer = max(self.control["steering_pwm_min"], min(self.control["steering_pwm_max"], steer))

        throttle = self.speed["cruise_pwm"]
        throttle -= min(1.0, abs(error) / max(self.control["max_steer_error_for_cruise"], 0.01)) * self.speed["turn_slowdown"] * 100
        objects = [item for item in detections if item.label in ("bk", "be", "bg", "br")]
        if objects:
            area = max(item.area / (frame_shape[0] * frame_shape[1]) for item in objects)
            throttle -= min(1.0, area / self.control["close_object_area_ratio"]) * self.speed["near_object_slowdown"] * 100
            confidence = max(item.confidence for item in objects if not item.tracked) if any(
                not item.tracked for item in objects) else max(item.confidence for item in objects)
            throttle -= (1.0 - confidence) * self.speed["low_confidence_slowdown"] * 100
            if all(item.tracked for item in objects):
                throttle -= self.speed["low_confidence_slowdown"] * 100
        metric_start = self.control.get("metric_slowdown_start_m", 0.0)
        if decision.distance_m is not None and metric_start > 0:
            closeness = max(0.0, 1.0 - decision.distance_m / metric_start)
            throttle -= closeness * self.speed.get("metric_near_slowdown", 0.0) * 100
        if decision.state.value == "S2_PASS_BK":
            throttle = min(throttle, self.speed["black_pass_pwm"])
        elif decision.state.value == "S2_ARC_TO_BE":
            throttle = min(throttle, self.speed["arc_pwm"])
        elif decision.state.value == "S3_APPROACH_BE":
            throttle = min(throttle, self.speed["finish_approach_pwm"])
        elif decision.state.value == "S3_CONTACT_STOP":
            throttle = min(throttle, self.speed["finish_push_pwm"])
        if decision.target_x is None and decision.state.value not in ("S2_PASS_BK", "S2_ARC_TO_BE", "S3_CONTACT_STOP"):
            throttle = self.control["throttle_pwm_stop"]
        force_stop = decision.stop or (
            decision.target_x is None
            and decision.state.value not in ("S2_PASS_BK", "S2_ARC_TO_BE", "S3_CONTACT_STOP")
        )
        throttle = self.control["throttle_pwm_stop"] + (throttle - self.control["throttle_pwm_stop"]) * decision.speed_hint
        if force_stop:
            throttle = self.control["throttle_pwm_stop"]

        max_step = self.control["max_pwm_change_per_s"] * dt
        steer = max(self.previous_steer - max_step, min(self.previous_steer + max_step, steer))
        if not force_stop:
            throttle = max(self.previous_throttle - max_step, min(self.previous_throttle + max_step, throttle))
            throttle = max(self.speed["minimum_pwm"], min(self.speed["maximum_pwm"], throttle))
        else:
            throttle = self.control["throttle_pwm_stop"]
        self.previous_error, self.previous_steer, self.previous_throttle = error, steer, throttle
        return ActuatorCommand(round(steer), round(throttle))
