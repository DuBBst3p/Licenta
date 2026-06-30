// ================================================================
// feature_extractor.h  —  Adaptat pentru structura REALA Levin
//
// Levin: accData = 162 chars hex
//   [0:12]  = magnetometru (3 x 4 hex chars)
//   [12:162]= 25 sample-uri IMU (25 x 6 hex chars = ax+ay+az)
//
// Conversie conform DataDescription Levin:
//   acc_float = int8(hex) * 0.01536   [G]
//   mag_float = int16(hex) * 0.00048828125  [T]
//
// Buffer circular: 1 rand accData = 1 secunda = 25 sample-uri
// Fereastra driving:  2s = 50 sample-uri
// Fereastra wear:     5s = 125 sample-uri
// ================================================================
#pragma once
#include <Arduino.h>
#include <math.h>

#define WINDOW_SEC_DRIVING  2
#define WINDOW_SEC_WEAR     5
#define IMU_HZ              25
#define SAMPLES_DRIVING     (WINDOW_SEC_DRIVING * IMU_HZ)   // 50
#define SAMPLES_WEAR        (WINDOW_SEC_WEAR    * IMU_HZ)   // 125
#define N_FEAT_DRIVING      12
#define N_FEAT_WEAR         10
#define BUF_SIZE            SAMPLES_WEAR

struct LevinSample {
  float ax, ay, az;
  float mx, my, mz;
};

struct OBD2Data {
  float rpm, speed, cTemp, eLoad, maf, tAdv, tPos;
  bool  valid;
};

static float _mean(const float *a, int n){float s=0;for(int i=0;i<n;i++)s+=a[i];return s/n;}
static float _std(const float *a,int n,float m){float s=0;for(int i=0;i<n;i++){float d=a[i]-m;s+=d*d;}return sqrtf(s/n)+1e-8f;}
static float _peak(const float *a,int n){float mx=0;for(int i=0;i<n;i++)if(fabsf(a[i])>mx)mx=fabsf(a[i]);return mx;}
static float _jerk(const float *a,int n){float s=0;for(int i=1;i<n;i++){float d=a[i]-a[i-1];s+=d*d;}return sqrtf(s/(n-1));}

class FeatureExtractor {
public:
  FeatureExtractor():_idx(0),_count(0),_hb(0),_va(0){
    memset(_ax,0,sizeof(_ax));memset(_ay,0,sizeof(_ay));
    memset(_az,0,sizeof(_az));memset(_mz,0,sizeof(_mz));
  }

  void push(const LevinSample &s){
    _ax[_idx]=s.ax;_ay[_idx]=s.ay;_az[_idx]=s.az;_mz[_idx]=s.mz;
    _idx=(_idx+1)%BUF_SIZE;
    if(_count<BUF_SIZE)_count++;
  }

  bool extractDriving(float feat[N_FEAT_DRIVING]){
    if(_count<SAMPLES_DRIVING)return false;
    float ax[SAMPLES_DRIVING],ay[SAMPLES_DRIVING],az[SAMPLES_DRIVING],mz[SAMPLES_DRIVING];
    _copy(ax,ay,az,mz,SAMPLES_DRIVING);
    float gz[SAMPLES_DRIVING]; gz[0]=0;
    for(int i=1;i<SAMPLES_DRIVING;i++) gz[i]=(mz[i]-mz[i-1])*IMU_HZ;
    float axm=_mean(ax,SAMPLES_DRIVING),aym=_mean(ay,SAMPLES_DRIVING);
    float azm=_mean(az,SAMPLES_DRIVING),gzm=_mean(gz,SAMPLES_DRIVING);
    feat[0]=axm; feat[1]=aym; feat[2]=azm;
    feat[3]=_std(ax,SAMPLES_DRIVING,axm); feat[4]=_std(ay,SAMPLES_DRIVING,aym);
    feat[5]=_std(az,SAMPLES_DRIVING,azm);
    feat[6]=_peak(ax,SAMPLES_DRIVING);    feat[7]=_peak(ay,SAMPLES_DRIVING);
    feat[8]=gzm; feat[9]=_std(gz,SAMPLES_DRIVING,gzm);
    feat[10]=_jerk(ax,SAMPLES_DRIVING);   feat[11]=_jerk(ay,SAMPLES_DRIVING);
    return true;
  }

  bool extractWear(const OBD2Data &obd, float feat[N_FEAT_WEAR]){
    if(_count<SAMPLES_WEAR)return false;
    float ax[SAMPLES_WEAR],ay[SAMPLES_WEAR],az[SAMPLES_WEAR],mz[SAMPLES_WEAR];
    _copy(ax,ay,az,mz,SAMPLES_WEAR);
    float az_g[SAMPLES_WEAR];
    for(int i=0;i<SAMPLES_WEAR;i++) az_g[i]=az[i]-1.0f;
    float azgm=_mean(az_g,SAMPLES_WEAR);
    feat[0]=_std(az_g,SAMPLES_WEAR,azgm);
    feat[1]=_peak(az_g,SAMPLES_WEAR);
    feat[2]=(float)_hb/3.0f;
    feat[3]=constrain(obd.rpm/6500.0f,0,1);
    feat[4]=(obd.rpm>5000)?1.0f:0.0f;
    feat[5]=constrain((obd.cTemp-40.0f)/80.0f,0,1);
    feat[6]=constrain(obd.eLoad/100.0f,0,1);
    feat[7]=constrain(obd.speed/120.0f,0,1);
    feat[8]=constrain(obd.maf/60.0f,0,1);
    feat[9]=constrain(_peak(ay,SAMPLES_WEAR)/0.8f,0,1);
    _hb=0; _va=0;
    return true;
  }

  void registerEvent(int cls){if(cls==3)_hb++;if(cls==2)_va++;}
  int  count() const { return _count; }

private:
  float _ax[BUF_SIZE],_ay[BUF_SIZE],_az[BUF_SIZE],_mz[BUF_SIZE];
  int   _idx,_count,_hb,_va;

  void _copy(float *ax,float *ay,float *az,float *mz,int n){
    int s=(_idx-n+BUF_SIZE)%BUF_SIZE;
    for(int i=0;i<n;i++){int j=(s+i)%BUF_SIZE;ax[i]=_ax[j];ay[i]=_ay[j];az[i]=_az[j];mz[i]=_mz[j];}
  }
};

// ── Decoder hex Levin (pentru replay sau debug) ──────────────────
namespace LevinDecoder {
  static inline float acc_hex(const char *h){
    char b[3]={h[0],h[1],0}; int x=(int)strtol(b,nullptr,16);
    if(x>127)x-=256; return (float)x*0.01536f;
  }
  static inline float mag_hex(const char *h){
    char b[5]={h[0],h[1],h[2],h[3],0}; int x=(int)strtol(b,nullptr,16);
    if(x>32767)x-=65536; return (float)x*0.00048828125f;
  }
  static int decode(const char *hex162, LevinSample *out25,
                    float &mx, float &my, float &mz){
    if(!hex162||strlen(hex162)!=162)return 0;
    mx=mag_hex(hex162);my=mag_hex(hex162+4);mz=mag_hex(hex162+8);
    const char *a=hex162+12;
    for(int i=0;i<25;i++){
      out25[i].ax=acc_hex(a+i*6);
      out25[i].ay=acc_hex(a+i*6+2);
      out25[i].az=acc_hex(a+i*6+4);
      out25[i].mx=mx;out25[i].my=my;out25[i].mz=mz;
    }
    return 25;
  }
}
