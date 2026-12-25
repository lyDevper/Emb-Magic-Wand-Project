#include "SerialController.h"

bool SerialController::begin() {
  requests=xQueueCreate(8,sizeof(Request));
  replies=xQueueCreate(10,sizeof(Reply));
  snapshot=xQueueCreate(1,sizeof(StageState));
  return requests && replies && snapshot;
}

static void sendPacket(JsonDocument& d) {
  d["v"]=1;
  serializeJson(d,Serial);
  Serial.write('\n');
}

void SerialController::reply(uint32_t id, const char* error) {
  JsonDocument d;
  d["type"]=error?"error":"ack";
  d["id"]=id;
  if (error) d["code"]=error;
  else d["ok"]=true;
  sendPacket(d);
}

void SerialController::handle() {
  JsonDocument d;
  // ArduinoJson stops at the closing brace. Reject any trailing payload.
  struct Reader {
    const char* data;
    size_t size, pos=0;
    int read() { return pos<size ? uint8_t(data[pos++]) : -1; }
    size_t readBytes(char* dst,size_t count) {
      size_t n=0;
      while (pos<size && n<count) dst[n++]=data[pos++];
      return n;
    }
  } input{line,used};
  if (deserializeJson(d,input) || !d.is<JsonObject>()) return reply(0,"JSON");
  while (input.pos<used) {
    int c=input.read();
    if (c!=' ' && c!='\r' && c!='\t') return reply(0,"JSON");
  }
  if (d["v"]!=1) return reply(0,"VERSION");
  Request r{};
  r.received=millis();
  bool frame=d["type"]=="frame";
  auto key=frame?"seq":"id";
  if (!d[key].is<uint32_t>()) return reply(0,"ID");
  r.id=d[key].as<uint32_t>();
  if (d["type"]=="hello" || d["type"]=="ping") {
    bool hello=d["type"]=="hello";
    if (hello) subscribed=true;
    heartbeat=millis();
    d.clear();
    d["type"]=hello?"info":"pong";
    d["id"]=r.id;
    if (hello) {
      d["device"]="MagicalTheaterStage";
      d["firmware"]="3.0.0";
      d["rows"]=4;
      d["cols"]=4;
      for (auto p:patterns) d["patterns"].add(p);
    }
    return sendPacket(d);
  }
  if (state.output==STARTING || state.output==FAULT) return reply(r.id,"NOT_READY");
  if (frame) {
    r.action=FRAME;
    if (!d["h"].is<JsonArray>() || d["h"].size()!=16) return reply(r.id,"FRAME_SIZE");
    for (int i=0;i<16;++i) {
      auto x=d["h"][i];
      if (!x.is<uint8_t>() || x.as<int>()>100) return reply(r.id,"HEIGHT");
      r.h[i]=x.as<int>();
    }
  } else if (d["type"]=="cmd") {
    static const char* names[]={"home","stop","release","resume","setup_down","run","play"};
    int n=0;
    while(n<7 && d["cmd"]!=names[n]) ++n;
    if(n==7) return reply(r.id,"COMMAND");
    r.action=Action(n);
    if(r.action==PLAY) {
      while(r.pattern<4 && d["pattern"]!=patterns[r.pattern]) ++r.pattern;
      if(r.pattern==4 || !d["speed"].is<float>() || !d["max_h"].is<int>() ||
         !d["repeat"].is<bool>()) return reply(r.id,"PLAY_FIELDS");
      r.speed=d["speed"];
      r.height=d["max_h"];
      r.repeat=d["repeat"];
      if(!(r.speed>=.3f && r.speed<=2) || r.height<20 || r.height>100)
        return reply(r.id,"RANGE");
    }
  } else return reply(r.id,"TYPE");
  if (!xQueueSend(requests,&r,0)) reply(r.id,"BUSY");
}

void SerialController::publish() {
  static const char* modes[]={"idle","manual","pattern","setup"};
  static const char* outputs[]={"initializing","holding","moving","released","fault"};
  JsonDocument d;
  d["type"]="telemetry";
  d["ms"]=millis();
  d["mode"]=modes[state.mode];
  d["servo"]=outputs[state.output];
  d["driver_ok"]=state.output!=FAULT && state.output!=STARTING;
  d["pattern"]=state.mode==PATTERN?patterns[state.pattern]:"";
  d["progress"]=state.progress;
  for (auto x:state.target) d["target"].add(x);
  for (auto x:state.current) d["current"].add(x);
  sendPacket(d);
}

void SerialController::update() {
  if (!snapshot || !requests || !replies) return;
  xQueuePeek(snapshot,&state,0);
  Reply result;
  while(xQueueReceive(replies,&result,0)) reply(result.id,result.error);
  for (int i=0;i<128 && Serial.available();++i) {
    int ch=Serial.read();
    if(ch=='\n') {
      if(used>512) reply(0,"TOO_LONG");
      else if(used) handle();
      used=0;
    } else if(used<513) line[used++]=ch;
  }
  if(millis()-heartbeat>3500) subscribed=false;
  if(subscribed && millis()-published>=100) {
    published=millis();
    publish();
  }
}

