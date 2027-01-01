#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>

// Payload-only CRC-8/MAXIM-DOW, independently matched to the user-provided
// BrewieApplication crcTable symbol and archived frontend frames. No lookup
// table in SRAM. The 8-bit packet ID and length are not checksum-protected.
static inline uint8_t RBCommandCheckByte(const char* payload, uint8_t length) {
  uint8_t crc=0;
  for(uint8_t i=0;i<length;++i) {
    crc ^= (uint8_t)payload[i];
    for(uint8_t bit=0;bit<8;++bit) crc=(crc&1U)?(uint8_t)((crc>>1)^0x8CU):(uint8_t)(crc>>1);
  }
  return crc;
}

// Stack-only helpers; no heap, actuator access,
// or physical fault threshold. Wire fields retain their legacy order/format.
class RBStatusBuilder {
  char* bytes;
  const size_t capacity;
public:
  size_t used;
  bool valid;
  RBStatusBuilder(char* p,size_t n):bytes(p),capacity(n),used(0),valid(n>0){if(n)bytes[0]=0;}
  void append(const char* fmt,...) {
    if(!valid)return;
    va_list ap;va_start(ap,fmt);
    const int n=vsnprintf(bytes+used,capacity-used,fmt,ap);va_end(ap);
    if(n<0 || (size_t)n>=capacity-used){valid=false;return;}
    used+=(size_t)n;
  }
  bool insert(size_t at,const char* text,size_t length) {
    if(!valid || at>used || length>=capacity-used)return false;
    memmove(bytes+at+length,bytes+at,used-at+1);
    memcpy(bytes+at,text,length);used+=length;return true;
  }
};

static inline unsigned RBWireU16(float value) {
  if(!isfinite(value) || value<=0)return 0;
  if(value>=65535.0f)return 65535;
  return (unsigned)(uint16_t)value;
}

// Offsets are relative to the payload, not the UART frame. Empty/trailing fields
// and non-printable bytes are rejected. At most command + 22 parameters.
struct RBCommandFields {
  uint8_t offsets[23], lengths[23], count;
  bool parse(const char* text) {
    count=0;uint8_t start=0;
    for(uint8_t i=0;i<=116;++i){
      const uint8_t c=(uint8_t)text[i];
      if(!c || c==' '){
        if(i==start || count>=23)return false;
        offsets[count]=start;lengths[count++]=i-start;
        if(!c)return true;
        start=i+1;
      }else if(c<33 || c>126)return false;
    }
    return false;
  }
  bool integer(const char* p,uint8_t field,uint16_t& value,bool& negative) const {
    if(field>=count)return false;
    uint8_t i=offsets[field],end=i+lengths[field];value=0;negative=false;
    if(p[i]=='-'){negative=true;if(++i==end)return false;}
    for(;i<end;++i){
      if(p[i]<'0'||p[i]>'9')return false;
      const uint8_t digit=p[i]-'0';
      if(value>(32767U-digit)/10U)return false;
      value=value*10U+digit;
    }
    return true;
  }
  bool number(const char* p,uint8_t field,float& value) const {
    if(field>=count)return false;
    // strtod consumes only this bounded token; no partial-number acceptance.
    char token[117];const uint8_t n=lengths[field];
    memcpy(token,p+offsets[field],n);token[n]=0;
    char* end=0;const double result=strtod(token,&end);
    if(end==token || *end || !isfinite(result) || result>FLT_MAX || result<-FLT_MAX)return false;
    value=(float)result;return isfinite(value);
  }
};

static inline bool RBParseRecipe(const char* payload,const RBCommandFields& f,int16_t* values,bool& negative) {
  if((f.count!=22 && f.count!=23) || f.lengths[0]!=4 || memcmp(payload,"P103",4))return false;
  negative=false;
  for(uint8_t i=0;i<22;++i)values[i]=0;
  for(uint8_t i=1;i<f.count;++i){
    uint16_t value;bool sign;
    if(!f.integer(payload,i,value,sign))return false;
    negative|=sign;
    const uint8_t index=i-1;
    // Limits reflect actual destination types / driver API, not invented
    // physical calibration. Existing negative-magnitude + P303 is preserved.
    if(index==0 && value>127)return false; // currStep is int8_t
    if((index==13 || index==14) && value>255)return false; // pump API uint8_t
    if((index==2 || index==3 || (index>=6 && index<=12) || index==19 || index==20)
       && value>225 && value!=255)return false; // valve API
    if(index==17 && value>10)return false; // supported primary-step cases
    if(index==18 && value>8)return false; // supported secondary-step cases
    values[index]=(int16_t)value;
  }
  return true;
}

static inline bool RBValidateCalibration(const char* p, const RBCommandFields& f) {
  if(f.count!=6)return false;
  for(uint8_t i=1;i<6;++i){
    float n;
    if(!f.number(p,i,n) || (i==1 && n<=0) || (i==2 && (n<0 || n>65535)))return false;
  }
  return true;
}

static inline bool RBValidateCommand(const char* p) {
  RBCommandFields f;if(!f.parse(p) || p[0]!='P')return false;
  // The original 4.1.0 frontend emits the three-character P80 calibration
  // command. Keep the existing five-field bounds and CRC gate.
  if(f.lengths[0]==3 && memcmp(p,"P80",3)==0)return RBValidateCalibration(p,f);
  if(f.lengths[0]!=4)return false;
  for(uint8_t i=1;i<4;++i)if(p[i]<'0'||p[i]>'9')return false;
  const unsigned code=(p[1]-'0')*100U+(p[2]-'0')*10U+p[3]-'0';
  if(code==103){int16_t values[22];bool negative;return RBParseRecipe(p,f,values,negative);}
  if(code>=800 && code<=899)return RBValidateCalibration(p,f);
  switch(code){
    case 128:case 150:case 151:{
      float n;return f.count==2 && f.number(p,1,n) && n>=-1 && n<=32767;
    }
    case 205:case 998:case 999:
      if(f.count==1)return code!=205;
      return f.count==2 && f.lengths[1]==1 && (p[f.offsets[1]]=='0'||p[f.offsets[1]]=='1');
    case 110:case 111:case 112:case 113:case 114:case 115:
    case 116:case 117:case 118:case 119:case 120:case 121:
    case 122:case 123:case 124:case 125:case 126:case 127:
    case 129:case 130:case 131:case 132:case 133:case 134:
    case 135:case 136:case 137:case 200:case 201:case 202:case 204:
      return f.count==1;
    default:return false;
  }
}
