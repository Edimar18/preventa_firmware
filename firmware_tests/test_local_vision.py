"""Host checks of the actual freshness/confirmation policy compiled into Main."""
from pathlib import Path
import subprocess
import tempfile
import unittest
ROOT = Path(__file__).resolve().parents[1]

class LocalVisionTests(unittest.TestCase):
    def test_confirmation_recovery_expiry_and_duplicate_frames(self):
        code = r'''
#include <assert.h>
#include "vision_policy.h"
int main() {
 preventa::VisionEvidence v;
 assert(v.state(1000)==0);
 assert(v.observe(2000,1,95)); assert(v.state(2000)==0);
 assert(!v.observe(2500,1,95)); // same frame never counts twice
 v.observe(4000,2,90); assert(v.state(4000)==0);
 v.observe(6000,3,81); assert(v.state(6000)==3);
 v.observe(8000,4,20); assert(v.state(8000)==3);
 v.observe(10000,5,10); v.observe(12000,6,20); assert(v.state(12000)==0);
 v.observe(14000,7,95); v.observe(16000,8,95); v.observe(18000,9,95);
 assert(v.state(18000)==3); assert(v.state(30001)==0);
 v.observe(32000,10,95); assert(v.state(32000)==0); // expired positives do not combine
 assert(!v.observe(33000,11,101));
 v.clear(); assert(v.state(34000)==0);
}
'''
        with tempfile.TemporaryDirectory() as temp:
            src=Path(temp)/'test.cpp'; exe=Path(temp)/'test'; src.write_text(code)
            subprocess.run(['g++','-std=c++11','-I'+str(ROOT/'ESP32-MAIN-FINAL/PREVENTA_ESP32_Main'),str(src),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

    def test_visual_only_does_not_force_emergency_and_normal_frames_are_local(self):
        main=(ROOT/'ESP32-MAIN-FINAL/PREVENTA_ESP32_Main/PREVENTA_ESP32_Main.ino').read_text()
        cam=(ROOT/'ESP32-CAM-FINAL/PREVENTA_ESP32_CAM/PREVENTA_ESP32_CAM.ino').read_text()
        initial=main.split('int stepInitialTierEstimate(SensorStates& st, int& tier_floor) {')[1].split('FusionData stepFusionLogic')[0]
        final=main.split('int stepFinalTierDecision(int initial_tier, int tier_floor, FusionData& f, SensorStates& st) {')[1].split('ResponseData stepResponseEngine')[0]
        self.assertNotIn('if (cam == 3) {\n        tier_floor = 5;',initial)
        self.assertIn('if (cam == 3) tier_floor = max(tier_floor, 3)',initial)
        self.assertNotIn('candidate = max(candidate, 5)',final)
        watch=cam.split('void localVisionWatch() {')[1].split('bool initializeCameraSensor')[0]
        self.assertNotIn('Serial.write',watch)
        self.assertIn('VISION:',watch)
        self.assertIn('g_cam_alert_stream_verified',main)
