"""离板核对。模拟的遥测只在内存中使用，不能进入实测结果。"""
import unittest

import analyze_angles as a


class AngleTest(unittest.TestCase):
    def test_measured_manual_position_and_resolution(self):
        mid, low, high = a.angle(118, 105, 266, 1)
        self.assertAlmostEqual(mid, 2.79794, places=5)
        self.assertAlmostEqual(low, 2.57818, places=5)
        self.assertAlmostEqual(high, 3.01845, places=5)
        self.assertEqual(a.angle(105, 118, 266, 1), (-mid, -high, -low))

    def test_no_extrapolation_or_claim_below_resolution(self):
        self.assertIsNone(a.zero(1324, (2, 1, 3), 1368, (1, 0, 2)))
        self.assertIsNone(a.zero(1324, (2, 1, 3), 1368, (-.1, -1, .8)))
        self.assertEqual(a.zero(1324, (2, 1, 3), 1368, (-2, -3, -1)), 1346)

    def test_partial_height_does_not_become_horizontal(self):
        self.assertIsNone(a.angle(105, None, 266, 1))
        self.assertIsNone(a.angle(None, None, 266, 1))
        for distance in [0, -1, float('nan')]:
            with self.assertRaises(ValueError):
                a.angle(105, 105, distance, 1)

    def test_return_trip_and_stop_have_separate_evidence(self):
        # 同一 PWM 去回各出现一次。返回时故意给旧序号，不能复用去程的到位回读。
        rows = []
        for i, tick in enumerate((1324, 1280, 1236, 1280, 1324)):
            rows.append(dict(event='tx', plateau_index=str(i), command_seq=str(i),
                             target_pwm_ticks=str(tick)))
            rows.append(dict(event='remote', command_seq=str(1 if i == 3 else i),
                             target_pwm_ticks=str(tick), output_pwm_ticks=str(tick),
                             result='0', remote_enabled='1'))
        rows.append(dict(event='stop_requested'))
        stopped = dict(event='remote', remote_enabled='0', output_pwm_ticks='1324')
        end = dict(event='stop_confirmed')
        outputs, status = a.readback(rows + [stopped, end], 'A')
        self.assertEqual(outputs, [1324, 1280, 1236, None, 1324])
        self.assertEqual(status, 'confirmed')
        self.assertEqual(a.readback(rows + [end], 'A')[1], 'unconfirmed')
        self.assertEqual(a.readback(rows + [stopped, dict(event='stop_unconfirmed')], 'A')[1],
                         'unconfirmed')
        self.assertEqual(a.readback(rows[:-1] + [dict(event='abort')] + rows[-1:]
                                    + [stopped, end], 'A')[1], 'aborted_confirmed')
        with self.assertRaises(ValueError):
            a.readback(rows + [stopped, end], 'B')

    def test_resume_after_stop_keeps_global_direction(self):
        # 首档由 1324 直接降至 1236，局部档号从 0 开始，不虚构中间档。
        rows = [dict(event='tx', plateau_index='0', command_seq='11', target_pwm_ticks='1236'),
                dict(event='remote', command_seq='11', target_pwm_ticks='1236',
                     output_pwm_ticks='1236', remote_enabled='1', result='0'),
                dict(event='stop_requested'), dict(event='remote', remote_enabled='0',
                                                    output_pwm_ticks='1324'),
                dict(event='stop_confirmed')]
        self.assertEqual(a.readback(rows, 'A', 2), ([1236, None, None], 'confirmed'))

    def test_separate_attempts_cannot_overwrite_measured_stages(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'scan_map.csv').write_text('side,group,start,count,trial\n'
                                              'left,A,0,2,old\nleft,A,1,4,new\n')
            with self.assertRaises(ValueError):
                a.segments(path)

    def test_timeout_does_not_erase_prior_measured_output(self):
        # 超时撤销使能后的 1324 是保护动作，不能覆盖此前已观察到的 1280。
        rows = [dict(event='tx', plateau_index='0', command_seq='1', target_pwm_ticks='1280'),
                dict(event='remote', command_seq='1', target_pwm_ticks='1280',
                     output_pwm_ticks='1280', remote_enabled='1', result='0'),
                dict(event='remote', command_seq='1', target_pwm_ticks='1324',
                     output_pwm_ticks='1324', remote_enabled='0', result='2'),
                dict(event='abort'), dict(event='stop_requested'),
                dict(event='remote', remote_enabled='0', output_pwm_ticks='1324'),
                dict(event='stop_confirmed')]
        ticks, status = a.readback(rows, 'A', 1)
        self.assertEqual((ticks[0], status), (1280, 'aborted_confirmed'))

    def test_handoff_uses_previous_output_only_at_shared_neutral(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'scan_map.csv').write_text('side,group,start,count,trial\n'
                                              'left,A,2,3,later\nleft,B,1,4,next\n')
            logs = a.segments(path)
            self.assertEqual(logs['left','B',0], (None, 'missing', 'later'))
            self.assertNotIn(('right','B',0), logs)

    def test_fixed_right_height_never_invents_a_second_scan(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'manual.csv').write_text('lcd_ticks,plan_pwm_us,D_mm,hL_mm,hR_mm,division_mm,fixed_right_mm\n'
                                           '1351,1688,266,118,105,1,105\n')
            (path/'heights.csv').write_text('group,index,ticks,left_mm,right_mm\n'
                'A,0,1324,118,\nA,1,1280,123,\nA,2,1236,,\nA,3,1280,124,\nA,4,1324,122,\n'
                'B,0,1324,122,\nB,1,1368,119,\nB,2,1412,116,\nB,3,1368,117,\nB,4,1324,121,\n')
            (path/'scan_map.csv').write_text('side,group,start,count,trial\nleft,A,0,5,L\n')
            (path/'L').mkdir()
            (path/'L/experiment_host_scan_1.csv').write_text(
                'event,plateau_index,command_seq,target_pwm_ticks,output_pwm_ticks,remote_enabled,result\n'
                'tx,0,42,1324,,,\nremote,,42,1324,1324,1,0\nstop_requested,,,,,,\n'
                'remote,,42,1324,1324,0,1\nstop_confirmed,,,,,,\n')
            rows, _ = a.analyze(path)
            self.assertEqual(rows[1]['status'], 'fixed_right')
            self.assertIsNone(rows[1]['right_output_ticks'])
            self.assertAlmostEqual(rows[1]['angle_deg'], 2.79794, places=5)
            self.assertIsNone(rows[3]['angle_deg'])
            self.assertEqual(rows[4]['status'], 'unchecked')
            self.assertTrue(all(v is None for g, k, v in a.metrics(rows)))

    def test_shared_neutral_rejects_mismatched_heights(self):
        # 同一回读只应绑定一份读数。若另测了 B 起点，需有独立扫描记录。
        from pathlib import Path
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as d:
            path = Path(d)
            (path/'manual.csv').write_text('lcd_ticks,D_mm,hL_mm,hR_mm,division_mm,fixed_right_mm\n'
                                           '1351,266,118,105,1,105\n')
            (path/'heights.csv').write_text('group,index,ticks,left_mm,right_mm\n'
                'A,0,1324,118,\nA,1,1280,123,\nA,2,1236,126,\nA,3,1280,124,\nA,4,1324,122,\n'
                'B,0,1324,119,\nB,1,1368,119,\nB,2,1412,116,\nB,3,1368,117,\nB,4,1324,121,\n')
            (path/'scan_map.csv').write_text('side,group,start,count,trial\n'
                                              'left,A,2,3,last\nleft,B,1,4,next\n')
            with self.assertRaises(ValueError):
                a.analyze(path)
