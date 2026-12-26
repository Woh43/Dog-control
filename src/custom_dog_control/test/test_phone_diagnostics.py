#!/usr/bin/env python3
"""Offline diagnostics tests. No ROS graph, radios or hardware required."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from phone_diagnostics import ORDER, STATUS, decode_diagnostics


def decode(mode='MPC_TROT', message='', **values):
    fields = dict(mode=mode, joint_array_order=ORDER, communication_ok='true')
    fields.update(values)
    pairs = [NS(key=k, value=v) for k, v in fields.items()]
    return decode_diagnostics(NS(status=[NS(name=STATUS, message=message, values=pairs)]))


class PhoneDiagnosticsTest(unittest.TestCase):
    def test_unrelated_diagnostics_payloads_are_not_accessed(self):
        class Unused:
            key = 'joint_position_rad'

            @property
            def value(self):
                raise AssertionError('Unneeded diagnostic payload read')

        status = NS(name=STATUS, values=[NS(key='mode', value='MPC_TROT'),
                                        Unused(), NS(key='attitude_slowdown', value='true')])
        self.assertEqual(decode_diagnostics(NS(status=[status]))['warning'], 26)

    def test_repeated_fault_does_not_cache_a_live_fault_mask_or_order(self):
        reason = 'State estimate invalid: motor communication is invalid; invalid_joint=6'
        for i, order, mask in ((0, ORDER, 1), (11, ORDER, 2048), (11, 'unknown', 0)):
            valid = [int(j != i) for j in range(12)]
            data = decode('FAULT', controller_fault_reason=reason, communication_ok='false',
                          joint_feedback_valid=json.dumps(valid), joint_array_order=order)
            self.assertEqual(data['fault_mask'], 64 if order == ORDER else 0)
            self.assertEqual(data['motor_mask'], mask)

    def test_reject_unrelated_or_ambiguous_diagnostics(self):
        other = NS(name='other', values=[])
        own = NS(name=STATUS, values=[NS(key='mode', value='PASSIVE')])
        for statuses in ([], [other], [own, own], [NS(name=STATUS, values=[])]):
            self.assertIsNone(decode_diagnostics(NS(status=statuses)))
        self.assertEqual(decode_diagnostics(NS(status=[other, own]))['warning'], 0)

    def test_december_25_fault_then_recovery_then_unrelated_outage(self):
        reason = ('State estimate invalid: motor communication is invalid; communication_ok=0; '
                  'io_last_event=deadline_exceeded; io_event_joint=6; io_motor_error=0; '
                  'invalid_joint=6,valid=0,q=0,dq=0')
        for communication, event, index, error, mask, warning in (
                ('false', 'deadline_exceeded', '6', '0', 64, 2),
                ('true', 'deadline_exceeded', '6', '0', 0, 0),
                ('false', 'motor_error', '0', '5', 4095, 6)):
            valid = [0 if mask & (1 << i) else 1 for i in range(12)]
            data = decode('FAULT', controller_fault_reason=reason, communication_ok=communication,
                          io_last_event=event, io_event_joint=index, io_motor_error=error,
                          joint_feedback_valid=json.dumps(valid), estimate_valid='false',
                          wbc_valid='false', imu_valid='false')
            self.assertEqual(data, dict(fault=2, fault_mask=64, fault_error=0,
                                        warning=warning, motor_mask=mask, motor_error=int(error)))

    def test_multi_joint_latch_does_not_bleed_into_live_mask(self):
        reason = ('State estimate invalid: motor communication is invalid; io_last_event=motor_error; '
                  'io_event_joint=0; io_motor_error=5; invalid_joint=0,valid=0; invalid_joint=11,valid=0')
        data = decode('FAULT', message=reason)
        self.assertEqual(data, dict(fault=6, fault_mask=2049, fault_error=5,
                                    warning=0, motor_mask=0, motor_error=0))
        self.assertEqual(decode('PASSIVE', controller_fault_reason=reason)['fault'], 0)

    def test_retained_or_recovered_event_is_not_live_failure(self):
        for event in ('late_recovered', 'retry_recovered', 'deadline_exceeded', 'motor_error'):
            data = decode('PASSIVE', io_last_event=event, io_event_joint='6',
                          io_timeout_count='25', io_motor_error='5', estimate_valid='false')
            self.assertFalse(any(data.values()))

    def test_explicit_joint_evidence_required(self):
        for raw in ('[0]', '[0,' * 12, 'null', json.dumps([None]*12), json.dumps([1]*12)):
            data = decode(communication_ok='false', io_event_joint='-1',
                          io_last_event='deadline_exceeded', joint_feedback_valid=raw)
            self.assertEqual((data['warning'], data['motor_mask']), (2, 0))
        data = decode(communication_ok='false', io_last_event='motor_error',
                      io_event_joint='2', io_motor_error='5', joint_feedback_valid=json.dumps([1]*11+[0]))
        self.assertEqual((data['warning'], data['motor_mask'], data['motor_error']), (1, 2048, 0))
        data = decode(communication_ok='false', io_last_event='no_response', io_event_joint='1',
                      joint_array_order='another order', joint_feedback_valid=json.dumps([0]*12))
        self.assertEqual(data['motor_mask'], 0)

    def test_event_codes_and_bounds(self):
        for code, event in enumerate(('unknown', 'deadline_exceeded', 'no_response', 'partial_response',
                                      'invalid_frame', 'motor_error', 'transport_error', 'retry_no_response'), 1):
            data = decode(communication_ok='false', io_last_event=event,
                          io_event_joint='11', io_motor_error='999')
            self.assertEqual((data['warning'], data['motor_mask'], data['motor_error']),
                             (code, 0 if code == 1 else 2048, 0))
        for value in ('-1', '12', '1.5', 'nan', '9999999999'):
            data = decode(communication_ok='false', io_last_event='motor_error',
                          io_event_joint=value, io_motor_error='-1')
            self.assertEqual((data['motor_mask'], data['motor_error']), (0, 0))

    def test_fault_prefix_is_authoritative(self):
        for reason, code in (
                ('State estimate invalid: IMU timestamp is in the future', 9),
                ('State estimate invalid: Invalid IMU sample', 9),
                ('State estimate invalid: kinematic estimator returned invalid state', 10),
                ('NMPC solver failure: backend unhealthy; mpc_error=IMU', 11),
                ('Safety fault: NMPC policy stale or invalid', 12),
                ('WBC consecutive failures', 13), ('base attitude limit', 14),
                ('base horizontal speed limit', 15), ('motor over-temperature', 19),
                ('Safety fault: physical emergency stop', 20), ('Software emergency stop', 21),
                ('Stand-up timed out before stable MPC handoff', 22), ('Lie-down blocked', 23),
                ('Invalid sampled Trot motor-PD command budget', 25),
                ('Missing host stance handoff effort latch', 29), ('invalid motor state', 30),
                ('FAULT', 31)):
            with self.subTest(reason=reason):
                data = decode('FAULT', message=reason+'; io_last_event=motor_error; io_event_joint=7',
                              io_last_event='motor_error', io_event_joint='7')
                self.assertEqual(data['fault'], code)
                self.assertEqual((data['fault_mask'], data['motor_mask']), (0, 0))
        for code, name in enumerate(('position', 'velocity', 'effort'), 16):
            reason = f'Safety fault: joint {name} limit: index=10; io_event_joint=7'
            data = decode('FAULT', controller_fault_reason=reason)
            self.assertEqual((data['fault'], data['fault_mask'], data['motor_mask']), (code, 1024, 0))

    def test_operational_warnings(self):
        self.assertEqual(decode('PASSIVE', startup_alignment_phase='aborted_restart_required')['warning'], 24)
        self.assertEqual(decode('MPC_STANCE', wbc_consecutive_failures='1')['warning'], 13)
        self.assertEqual(decode(attitude_slowdown='true')['warning'], 26)
        self.assertEqual(decode(attitude_slowdown='true', attitude_stop_requested='true')['warning'], 27)
        self.assertEqual(decode(motion_height_stop_requested='true')['warning'], 28)


if __name__ == '__main__':
    unittest.main()
