"""Opt-in experiments only. No hardware, calibration, limits or fault overrides."""
PROFILES = ('baseline', 'load_transfer', 'wbc_smooth', 'compliant', 'optimized')


def apply_profile(parameters, name, *, real):
    if name not in PROFILES:
        raise ValueError(f'unknown control_profile {name!r}')
    if name == 'baseline':
        return
    # The optimized profile is deliberately separate from experimental gains.
    if name == 'optimized':
        if real and not (parameters.get('stop_contact_transfer') and parameters.get('stop_height_recovery')):
            raise ValueError('optimized requires trot_stop_recovery:=true')
        parameters.update(reverse_neutral_rearm=True, posture_recovery=True,
                          stop_contact_transfer=True, stop_height_recovery=True)
        return
    if real and not parameters.get('stop_contact_transfer'):
        raise ValueError('Trot profiles require trot_stop_recovery:=true')
    parameters.update(trot_double_support_s=0.060, wbc_contact_force_ramp_s=0.048,
                      wbc_limit_trot_contact_reference=True,
                      wbc_max_contact_force_feedback_az_mps2=2.0,
                      wbc_redistribute_trot_load=True)
    # Keep load_transfer as the finite-difference control case.
    parameters['wbc_use_joint_acceleration_decision'] = name in ('wbc_smooth', 'compliant')
    if name == 'compliant':
        parameters.update(wbc_hip_stiffness=34.56, wbc_joint_stiffness=34.56,
                          wbc_calf_stiffness=51.84, wbc_joint_damping=2.2)
