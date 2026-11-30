"""Cartesian demonstration teacher for the fixed Waffle tabletop (metres, radians)."""
import numpy as np


def teacher_action(step, source, goal, tip, joints, base_yaw=0., place_pitch=.68, release_open=None, info=None):
    """base_yaw is the chassis heading in the world frame; joint yaw is relative to it.

    place_pitch is the tool pitch while lowering onto the goal (steeper keeps the wrist off
    nearby cubes). With release_open set, the fingers open only that far at release and open
    fully once the arm has lifted clear. info, if given, receives the IK cosine (|c| > 1 means
    the target was out of reach and got clipped).
    """
    yaw, shoulder_pitch, elbow_pitch, wrist_pitch, _ = joints
    forearm_pitch = shoulder_pitch + elbow_pitch
    tool_pitch = forearm_pitch + wrist_pitch
    # Use the physical tip and encoder values to locate the shoulder in the world.
    reach = (.024 * np.cos(shoulder_pitch) + .128 * np.sin(shoulder_pitch)
             + .124 * np.cos(forearm_pitch) + .126 * np.cos(tool_pitch))
    height = (-.024 * np.sin(shoulder_pitch) + .128 * np.cos(shoulder_pitch)
              - .124 * np.sin(forearm_pitch) - .126 * np.sin(tool_pitch))
    heading = base_yaw + yaw
    shoulder = tip - [reach * np.cos(heading), reach * np.sin(heading), height]

    def progress(start, duration):
        return np.clip((step - start) / duration, 0., 1.)

    transfer = progress(47, 10)
    upper_length, forearm_length = np.hypot(.024, .128), .124
    if place_pitch == 'auto':
        place_pitch = steepest_reachable_pitch(goal, source[2] + .006, shoulder, upper_length, forearm_length)
        if info is not None:
            info['place_pitch'] = place_pitch
    pitch = .80 + (place_pitch - .80) * transfer
    destination = (1 - transfer) * source[:2] + transfer * goal
    # Approach, lift, lower onto the target, then retreat with open fingers.
    lift = 1 - progress(10, 9) + progress(36, 9) - progress(58, 9) + progress(80, 9)
    target_z = source[2] + .006 + .061 * lift
    grip = -.0095 if 21 <= step < 69 else .012
    if release_open is not None and 69 <= step < 86:
        grip = release_open
    offset = destination - shoulder[:2]
    world_yaw = np.arctan2(offset[1], offset[0])
    yaw = np.arctan2(np.sin(world_yaw - base_yaw), np.cos(world_yaw - base_yaw))

    # The pad centre lies approximately 12 mm beyond the URDF tip.
    radius = np.linalg.norm(offset) - .138 * np.cos(pitch)
    up = target_z - shoulder[2] + .138 * np.sin(pitch)
    cosine = (radius**2 + up**2 - upper_length**2 - forearm_length**2) / (2 * upper_length * forearm_length)
    if info is not None:
        info['cosine'] = float(cosine)
    elbow = -np.arccos(np.clip(cosine, -1, 1))
    upper = np.arctan2(up, radius) - np.arctan2(
        forearm_length * np.sin(elbow), upper_length + forearm_length * np.cos(elbow))
    shoulder_pitch = np.arctan2(.128, .024) - upper
    elbow_pitch = -upper - elbow - shoulder_pitch
    return np.array([0., 0., yaw, shoulder_pitch, elbow_pitch, pitch - shoulder_pitch - elbow_pitch, grip])


def steepest_reachable_pitch(goal, z, shoulder, upper_length, forearm_length,
                             lowest=.60, highest=.95, margin=.97):
    """Steepest tool pitch in [lowest, highest] whose IK at the goal stays inside the workspace.

    A steeper pitch lifts the wrist away from cubes next to the goal, but the goal sits near the
    edge of reach, so how steep we can go depends on where the chassis is parked.
    """
    distance = np.linalg.norm(np.asarray(goal) - shoulder[:2])
    for pitch in np.arange(highest, lowest - 1e-9, -.01):
        radius = distance - .138 * np.cos(pitch)
        up = z - shoulder[2] + .138 * np.sin(pitch)
        cosine = (radius**2 + up**2 - upper_length**2 - forearm_length**2) / (2 * upper_length * forearm_length)
        if abs(cosine) <= margin:
            return float(pitch)
    return lowest
