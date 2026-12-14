"""返程末端保持车头合并平移，检查真实路线和实体/封路门禁。"""
from dataclasses import replace
import unittest

from path_planner.map_config import make_default_map
from path_planner.mission import plan_task_route
from path_planner.model import ChannelClosure, Rect


class FinishTranslationTests(unittest.TestCase):
    def test_both_docks_remove_terminal_turns_and_keep_final_stop_and_prior_actions(self):
        for origin in ((165,170),(2235,170)):
            for goal in ((165,170),(2235,170)):
                with self.subTest(origin=origin,goal=goal):
                    route = plan_task_route(make_default_map(),origin,None,goal)
                    self.assertTrue(route.success,route.reason)
                    finish = [p for p in route.execution_waypoints if p.stage=='FINISH']
                    self.assertTrue(any('PIVOT_BR_CW' in p.flags for p in finish))
                    self.assertFalse(any('TURN_IN_PLACE' in p.flags for p in finish))
                    self.assertEqual(finish[-1].point_mm,goal)
                    self.assertEqual(finish[-1].action,'FINISH')
                    self.assertIn('STOP_ACTION',finish[-1].flags)
                    expected_yaw = -90 if goal[0]<1200 else 90
                    self.assertEqual(finish[-1].yaw_deg,expected_yaw)
                    self.assertEqual(finish[-2].yaw_deg,expected_yaw)
                    self.assertIn('APPROACH',finish[-2].flags)
                    if goal[0]>1200:
                        # 末端IGNORE_YAW继承实际90度车头，最后100mm是横移，
                        # 前后均须独立停车，不能按旧名义180度误授予直线交接。
                        self.assertIn('STOP_ACTION',finish[-2].flags)
                        self.assertLessEqual(finish[-2].acceptance_mm,10)
                        self.assertLessEqual(finish[-1].acceptance_mm,10)
                    if goal[0]<1200:
                        self.assertFalse(any(p.point_mm==(165,375) for p in finish))
                    self.assertEqual([p.action for p in route.execution_waypoints if p.action!='NONE'],
                        ['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE',
                         'PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])
                    # 右侧沿安全通道已无末端旋转，无需再次删除航点。
                    if goal[0]<1200:self.assertIn('末端合并平移',route.reason)
                    self.assertFalse(any(item.startswith('FINISH@') and '保留停车转向' in item
                                         for item in route.reason.split('；')),route.reason)

    def test_blocked_shortcut_keeps_existing_stop_turn_path_and_reason(self):
        from path_planner.mission import _merge_finish_translation
        route = plan_task_route(make_default_map(),(165,170))
        # 构造原折线安全、斜向合流扫到额外实体的场景；不许可越过封路。
        before = [p for p in route.execution_waypoints if p.stage!='FINISH']
        template = route.execution_waypoints[-1]
        def p(xy,yaw,flags,action='NONE'):
            return replace(template,point_mm=xy,yaw_deg=yaw,flags=flags,action=action,motion='FORWARD')
        points = before + [p((300,700),-90,('PASS_THROUGH',)),
            p((300,375),-90,('PASS_THROUGH',)),p((300,375),180,('TURN_IN_PLACE',)),
            p((165,375),180,('PASS_THROUGH',)),p((165,375),-90,('TURN_IN_PLACE',)),
            p((165,170),-90,('STOP_ACTION','IGNORE_YAW'),'FINISH')]
        m = make_default_map()
        m.forbidden_rects.append(Rect(380,180,400,210))
        result,reason = _merge_finish_translation(m,points)
        self.assertEqual(result,points)
        self.assertIn('末端合并平移受阻',reason)
        m = make_default_map()
        # 直接构造封路夹具；GUI会禁止在启停区附近新增标记，几何层仍须拒绝此红块。
        m.closures.append(ChannelClosure('fixture',(320,310),Rect(240,220,400,400)))
        result,reason = _merge_finish_translation(m,points)
        self.assertEqual(result,points)
        self.assertIn('末端合并平移受阻',reason)


if __name__=='__main__':
    unittest.main()
