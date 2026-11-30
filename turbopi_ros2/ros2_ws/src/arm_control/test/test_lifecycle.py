"""Analytical motion tests and complete hardware-free lifecycle regressions."""
import copy
from dataclasses import replace
from pathlib import Path
import unittest
from arm_control.calibration import load_calibration
from arm_control.hardware import ServoHardware, OptionalPowerInterface, MockPowerInterface, OptionalPositionInterface
from arm_control.lifecycle import ArmLifecycle, State, load_lifecycle_config, validate_config
from arm_control.pca9685_driver import PwmTiming, HardwareError
from arm_control.trajectory import JointTrajectory, StreamingMotion

DIRECTORY = Path(__file__).resolve().parents[1] / 'config'


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.timing = PwmTiming(50, 25_000_000)
        self.joints = load_calibration(DIRECTORY/'arm_calibration.yaml', self.timing)
        self.config = load_lifecycle_config(DIRECTORY/'arm_lifecycle.simulation.json', self.joints)
        self.hardware = ServoHardware(self.joints, self.timing)
        self.stops = []
        self.arm = ArmLifecycle(self.joints, self.hardware, self.config, stop_base=self.stops.append)
        self.now = 0.0

    def advance(self, seconds, heartbeat=True):
        for unused in range(round(seconds/.02)):
            self.now += .02
            if heartbeat:
                self.arm.heartbeat(self.now)
            self.arm.tick(self.now)

    def ready(self):
        self.arm.request('confirm_parked', self.now)
        self.arm.request('initialize', self.now)
        self.advance(3)
        self.assertEqual(self.arm.state, State.READY, self.arm.fault_reason)

    def test_unknown_has_no_motion_or_driver_side_effects(self):
        self.assertIsNone(self.hardware.driver)
        for action in ('initialize','home','enable','park','shutdown','confirm_support','reset_fault'):
            with self.assertRaises(ValueError):
                self.arm.request(action, self.now)
        with self.assertRaises(ValueError):
            self.arm.command(list(self.joints), [0]*6, self.now)
        self.arm.stop()
        self.assertEqual(self.arm.state, State.UNKNOWN)
        self.assertFalse(self.arm.snapshot()['position_valid'])

    def test_supported_start_initializes_gradually_and_requires_enable(self):
        self.ready()
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.hardware.commanded, self.config['profiles']['HOME'])
        self.assertFalse(self.arm.snapshot()['motion_enabled'])
        self.assertFalse(self.arm.snapshot()['physical_arrival_verified'])
        with self.assertRaises(ValueError):
            self.arm.command(list(self.joints), [0]*6, self.now)
        self.arm.request('enable', self.now)
        self.assertTrue(self.arm.snapshot()['motion_enabled'])
        with self.assertRaises(ValueError):
            self.arm.request('initialize', self.now)

    def test_real_calibration_and_profiles_block_before_opening_driver(self):
        opened = []
        for flags in (False, True):
            if flags:
                self.config.update(simulation_only=False, physically_verified=True,
                                   hardware_commissioned=True, activation_validated=True)
            hardware = ServoHardware(self.joints, self.timing, mock=False, driver_factory=lambda: opened.append(True))
            arm = ArmLifecycle(self.joints, hardware, self.config)
            arm.request('confirm_parked', 0)
            arm.request('initialize', 0)
            arm.tick(.02)
            self.assertEqual(arm.state, State.FAULT)
            self.assertEqual(opened, [])

    def test_init_failure_fault_and_explicit_recovery(self):
        self.hardware.fail_initialize = True
        self.arm.request('confirm_parked', 0)
        self.arm.request('initialize', 0)
        self.advance(.1)
        self.assertEqual(self.arm.state, State.FAULT)
        with self.assertRaises(ValueError): self.arm.request('reset_fault', self.now)
        self.hardware.fail_initialize = False
        self.arm.request('reset_fault', self.now)
        self.assertEqual(self.arm.state, State.UNKNOWN)
        self.assertFalse(self.hardware.outputs_enabled)

    def test_partial_activation_failure_keeps_unknown_outputs_and_recoverable_fault(self):
        class PartialDriver:
            writes = 0
            def set_pulse_us(self, *args):
                self.writes += 1
                if self.writes == 2:
                    raise HardwareError('second channel failed')
            def disable_all(self):
                pass
        self.hardware.driver_factory = PartialDriver
        self.arm.request('confirm_parked', 0)
        self.arm.request('initialize', 0)
        self.advance(.2)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertFalse(self.hardware.outputs_known)
        self.assertFalse(self.arm.snapshot()['position_valid'])
        with self.assertRaises(ValueError):
            self.arm.request('reset_fault', self.now)
        self.arm.request('confirm_support', self.now)
        self.arm.request('reset_fault', self.now)
        self.assertEqual(self.arm.state, State.UNKNOWN)

    def test_external_measurement_requires_fresh_valid_timestamp(self):
        class Feedback(OptionalPositionInterface):
            measured_available = True
            sample = {'positions': [0]*6, 'stamp': 0.0, 'valid': True}
            def read(self):
                return self.sample
        feedback = Feedback()
        self.hardware.feedback = feedback
        self.arm.tick(.02)
        self.assertTrue(self.arm.snapshot()['measured_valid'])
        self.assertEqual(self.arm.snapshot()['measured'], [0]*6)
        self.arm.tick(1)
        self.assertFalse(self.arm.snapshot()['measured_valid'])
        self.assertEqual(self.arm.snapshot()['measured'], [])
        feedback.sample = {'positions': [0]*6, 'stamp': 2, 'valid': True}
        self.assertFalse(self.arm.snapshot()['measured_valid'])
        feedback.sample = [0]*6
        self.assertFalse(self.arm.snapshot()['measured_valid'])
        feedback.sample = {'positions': [float('nan')]*6, 'stamp': 1, 'valid': True}
        self.assertFalse(self.arm.snapshot()['measured_valid'])

    def test_invalid_attached_feedback_blocks_preflight_before_output_activation(self):
        class Feedback(OptionalPositionInterface):
            measured_available = True
            def read(self):
                return {'positions': [0]*6, 'stamp': -10, 'valid': True}
        self.hardware.feedback = Feedback()
        self.arm.request('confirm_parked', 0)
        self.arm.request('initialize', 0)
        self.advance(.1)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertFalse(self.hardware.outputs_enabled)
        self.assertIsNone(self.hardware.driver)

    def test_attached_feedback_failure_faults_without_claiming_measured_pose(self):
        self.ready()
        class Feedback(OptionalPositionInterface):
            measured_available = True
            def read(self):
                raise HardwareError('encoder disconnected')
        self.hardware.feedback = Feedback()
        self.advance(.02)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertFalse(self.arm.snapshot()['measured_valid'])
        self.assertEqual(self.arm.snapshot()['measured'], [])

    def test_fault_holds_pwm_and_reset_requires_support_then_reconfirmation(self):
        self.ready()
        prior = list(self.hardware.commanded)
        self.arm.stop()
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertTrue(self.hardware.outputs_enabled)
        self.assertEqual(self.hardware.commanded, prior)
        with self.assertRaises(ValueError): self.arm.request('reset_fault', self.now)
        self.arm.request('confirm_support', self.now)
        self.assertFalse(self.hardware.outputs_enabled)
        self.arm.request('reset_fault', self.now)
        self.assertEqual(self.arm.state, State.UNKNOWN)
        self.assertFalse(self.arm.position_known)
        self.advance(.2)
        self.assertFalse(self.hardware.outputs_enabled)

    def test_park_waits_for_support_and_shutdown_does_not_claim_power_off(self):
        self.ready()
        self.arm.request('shutdown', self.now)
        with self.assertRaises(ValueError): self.arm.request('confirm_support', self.now)
        self.advance(3)
        self.assertEqual(self.arm.state, State.PARKING)
        self.assertTrue(self.arm.command_complete)
        self.assertTrue(self.hardware.outputs_enabled)
        self.arm.request('confirm_support', self.now)
        self.advance(.02)
        self.assertEqual(self.arm.state, State.PARKED)
        self.assertFalse(self.hardware.outputs_enabled)
        self.assertTrue(self.hardware.power.read()['supply_enabled'])

    def test_supported_shutdown_with_observed_switch_can_report_poweroff(self):
        self.hardware.power = MockPowerInterface(switch_supported=True)
        self.arm.request('confirm_parked', 0)
        self.arm.request('shutdown', 0)
        self.advance(.02)
        self.assertEqual(self.arm.state, State.POWER_OFF)

    def test_disconnect_during_homing_faults_and_does_not_resume(self):
        self.arm.request('confirm_parked', 0)
        self.arm.request('initialize', 0)
        self.advance(.12)
        self.assertEqual(self.arm.state, State.HOMING)
        self.advance(1.1, heartbeat=False)
        self.assertEqual(self.arm.state, State.FAULT)
        prior = list(self.hardware.commanded)
        self.advance(.5)
        self.assertEqual(self.arm.state, State.FAULT)
        self.assertEqual(prior, self.hardware.commanded)
        self.assertTrue(self.stops)

    def test_interrupt_homing_and_parking(self):
        self.arm.request('confirm_parked',0)
        self.arm.request('initialize',0)
        self.advance(.12)
        self.arm.request('cancel',self.now)
        self.assertEqual(self.arm.state,State.FAULT)
        self.setUp()
        self.ready()
        self.arm.request('park',self.now)
        self.arm.request('cancel',self.now)
        self.assertEqual(self.arm.state,State.FAULT)
        self.assertTrue(self.hardware.outputs_enabled)

    def test_power_loss_during_initialization_invalidates_reference(self):
        self.arm.request('confirm_parked',0)
        self.arm.request('initialize',0)
        self.hardware.power.supply_enabled=False
        self.advance(.02)
        self.assertEqual(self.arm.fault_code,'POWER_LOSS')
        self.assertFalse(self.arm.position_known)
        self.assertFalse(self.arm.support_confirmed)

    def test_power_loss_while_ready_is_detected(self):
        self.ready()
        self.hardware.power.supply_enabled=False
        self.advance(.02)
        self.assertEqual(self.arm.state,State.FAULT)
        self.assertFalse(self.arm.position_known)

    def test_power_faults_and_missing_feedback(self):
        for field in ('undervoltage','overcurrent'):
            self.setUp(); self.ready()
            setattr(self.hardware.power,field,True)
            self.advance(.02)
            self.assertEqual(self.arm.state,State.FAULT)
            self.assertTrue(self.hardware.outputs_enabled)
        self.setUp(); self.ready()
        self.arm.request('enable',self.now)
        self.hardware.missing_feedback=True
        for unused in range(40):
            self.now+=.02
            if self.arm.state==State.TELEOPERATION:
                self.arm.command(list(self.joints),self.config['profiles']['TEST'],self.now)
            self.arm.tick(self.now)
        self.assertEqual(self.arm.state,State.FAULT)
        self.assertIn('feedback stale',self.arm.fault_reason)

    def test_streaming_twenty_hz_retarget_moves_and_bounds_acceleration(self):
        self.ready(); self.arm.request('enable',self.now)
        prior=list(self.hardware.commanded)
        old_velocity=[0]*6
        for unused in range(100):
            self.now+=.02
            self.arm.command(list(self.joints),self.config['profiles']['TEST'],self.now)
            self.arm.tick(self.now)
            for old,new in zip(old_velocity,self.arm._stream.velocity):
                self.assertLessEqual(abs(new-old),.3*.02+1e-10)
            self.assertTrue(all(abs(v)<=.15+1e-10 for v in self.arm._stream.velocity))
            old_velocity=list(self.arm._stream.velocity)
        self.assertNotEqual(prior,self.hardware.commanded)
        self.assertEqual(self.arm.state,State.TELEOPERATION)

    def test_watchdog_holds_and_invalid_commands_fault(self):
        self.ready(); self.arm.request('enable',self.now)
        self.advance(.6)
        self.assertEqual(self.arm.state,State.FAULT)
        self.assertIn('watchdog',self.arm.fault_reason)
        for values in ([float('nan')]*6,[100]*6,[True]*6):
            self.setUp(); self.ready(); self.arm.request('enable',self.now)
            with self.assertRaises((ValueError,TypeError)):
                self.arm.command(list(self.joints),values,self.now)
            self.assertEqual(self.arm.state,State.FAULT)

    def test_requested_commanded_estimated_never_claim_measured(self):
        self.ready(); self.arm.request('enable',self.now)
        self.arm.command(list(self.joints),self.config['profiles']['TEST'],self.now)
        snapshot=self.arm.snapshot()
        self.assertNotEqual(snapshot['requested'],snapshot['commanded'])
        self.assertFalse(snapshot['measured_available'])
        self.assertEqual(snapshot['measured'],[])
        self.assertEqual(snapshot['position_source'],'simulated_actual')
        self.arm.restart()
        self.assertFalse(self.arm.snapshot()['position_valid'])

    def test_configuration_and_collision_validation(self):
        for key,value in [('units','deg'),('joint_names',[]),('profiles',{'PARK':[0]*6}),
                          ('max_velocity_rad_s',[100]*6),('max_acceleration_rad_s2',[0]*6)]:
            config=copy.deepcopy(self.config); config[key]=value
            with self.assertRaises(ValueError): validate_config(config,self.joints)
        self.arm.collision_check=lambda values:False
        self.arm.request('confirm_parked',0);self.arm.request('initialize',0)
        self.advance(.1)
        self.assertEqual(self.arm.state,State.FAULT)

    def test_holding_overload_injection_and_release_gate(self):
        self.ready()
        with self.assertRaises(ValueError):self.arm.release_outputs()
        self.hardware.gravity_torques_nm[1]=1
        self.hardware.holding_limits_nm[1]=.1
        self.arm.request('enable',self.now)
        self.advance(.02)
        self.assertEqual(self.arm.state,State.FAULT)
        self.assertNotEqual(self.hardware.actual,self.hardware.commanded)


class TrajectoryTests(unittest.TestCase):
    def test_quintic_derivatives_limits_and_endpoints(self):
        t=JointTrajectory([0,0],[1,-.3],[.2,.1],[.3,.2],started=0)
        self.assertEqual(t.sample(0),[0,0])
        # Analytic derivatives of the chosen quintic, sampled over full domain.
        for index in range(1001):
            s=index/1000
            for d,v,a in zip([1,-.3],[.2,.1],[.3,.2]):
                velocity=abs(d*(30*s*s-60*s**3+30*s**4)/t.duration)
                acceleration=abs(d*(60*s-180*s*s+120*s**3)/t.duration**2)
                self.assertLessEqual(velocity,v+1e-9)
                self.assertLessEqual(acceleration,a+1e-9)
        self.assertEqual(t.sample(t.duration),[1,-.3])
        self.assertTrue(t.command_complete)

    def test_timeout_cancel_collision(self):
        t=JointTrajectory([0],[1],[1],[1],started=0)
        with self.assertRaises(TimeoutError):t.sample(t.timeout+.1)
        t.cancel()
        with self.assertRaises(ValueError):t.sample(.1)
        with self.assertRaises(ValueError):
            JointTrajectory([0],[1],[1],[1],started=0,collision_check=lambda q:q[0]<.5)


if __name__=='__main__':unittest.main()
