from pathlib import Path
import subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]

class CurrentRmsTests(unittest.TestCase):
    def test_ac_signal_is_not_cancelled_by_averaging_and_noise_is_measured(self):
        source=r'''
#include <assert.h>
#include <math.h>
#include "current_measurement.h"
int main(){
 AcsWindow s; s.mean=2.5f; const float noise=.025f;
 s.variance=noise*noise; assert(acsCurrentRms(s,2.5f,noise,.185f)<.001f);
 s.variance=powf(.185f*1.5f,2)+noise*noise;
 assert(fabsf(acsCurrentRms(s,2.5f,noise,.185f)-1.5f)<.001f);
 s.variance=powf(.100f*2.0f,2);assert(fabsf(acsCurrentRms(s,2.5f,0,.100f)-2.0f)<.001f);
 float means[]={2.49f,2.50f,2.50f,2.501f,2.7f};
 float variances[]={.0001f,.0001f,.0001f,.0001f,.02f};
 assert(acsCalibrationStable(means,variances)); // isolated transient is tolerated
 means[3]=2.55f;assert(!acsCalibrationStable(means,variances));
 means[3]=2.501f;variances[3]=.01f;assert(!acsCalibrationStable(means,variances));
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            src=Path(tmp)/'test.cpp';exe=Path(tmp)/'test';src.write_text(source)
            subprocess.run(['g++','-std=c++11','-I'+str(ROOT/'ESP32-MAIN-FINAL/PREVENTA_ESP32_Main'),str(src),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
