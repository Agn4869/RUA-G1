import unittest
from agent.step_intent import step_instruction


class StepIntentTest(unittest.TestCase):
    def test_draft(self):
        for text in ("双手靠近可乐罐两侧并保持", "把双手移到罐子两侧", "请让双掌慢慢合拢"):
            self.assertEqual(step_instruction(text), text)
        for prefix in ("AI单步 ", "ai 单步："):
            self.assertEqual(step_instruction(prefix+"抬高一点"), "抬高一点")

    def test_observation(self):
        for text in ("可乐在哪", "识别桌面", "双手靠近可乐罐了吗", "不要让双手靠近",
                     "双手靠近可乐只看仿真", "分步预演", "双手靠近罐子后停止", "execute_grasp"):
            self.assertIsNone(step_instruction(text))

    def test_unified(self):
        from agent.step_intent import live_intent
        for text in ("去找管子","去找罐子","把可乐罐放进果篮","继续向可乐罐两侧靠近","双手靠近可乐罐两侧并保持","下一阶段"):
            self.assertEqual(live_intent(text),"grasp")
        for text in ("右肩俯仰 +2°","向右移动一点","微调左手","双手向上移2厘米"):
            self.assertEqual(live_intent(text),"adjust")
        for text in ("可乐在哪","不要靠近可乐罐","现在合拢了吗"):
            self.assertEqual(live_intent(text),"observe")
