"""Native transaction tests for the offline stopped-plan replay."""
from test_native_static_events import compile_run, ROOT


def test_stopped_route_replay(tmp_path):
    compile_run(tmp_path, f'#include "{ROOT}/tools/search/static_route_replay.hpp"\n'+r'''
#include <cassert>
using namespace racer_task;
using Completion=StaticReviewBudget::Completion;
using Purpose=StaticReviewBudget::Purpose;

struct Case {
 TargetRegistry registry;
 StaticGuidanceEvents inbox;
 StaticRouteReplay replay{inbox};
 StaticMissionBudget mission{180.,10.,1.,2000.,100.,10.,"test"};
 BearingDecision decision;
 BearingCandidate goal;
 TargetObservation o;
 Case(){
  inbox.review_budget.policy="bounded";
  assert(mission.start(0.));
  decision.selected=goal.id=3;decision.cue_id=20;decision.changed=true;
  o.key={"uav0","session",7};o.first=1.;o.frame_version="map";
  o.has_bearing=true;o.direction={1,0,0};o.support=3;o.confidence=.6;
  capture(1.5);
 }
 void capture(double t){
  ++o.sequence;o.capture=t;o.support_first=t-.5;
  assert(registry.ingest(o,t).accepted);
  inbox.sync(registry,t);
 }
 auto take(double t){return inbox.start(t,replay.reservedSources());}
 bool plan(const StaticGuidanceEvents::Work& w,double now,int proposal){
  return replay.plan(w,false,2,20,decision,goal,proposal,mission,now,1.,.4);
 }
};

int main(){
 Case a;auto& q=a.inbox;auto& b=q.review_budget;
 auto& exec=a.replay;std::set<TargetKey> m{a.o.key};
 for(int j=0;j<3;++j){
  const double at=1.5+5*j;
  if(j)a.capture(at);
  auto w=a.take(at);assert(w);
  const auto token=w->token;const int id=10+j;
  assert(!exec.done(2,id,token,at));
  assert(!exec.plan(*w,true,1,20,a.decision,a.goal,id,a.mission,at,1.,.4));
  a.decision.changed=false;assert(!a.plan(*w,at,id));a.decision.changed=true;
  a.decision.cue_id=7;assert(!a.plan(*w,at,id));a.decision.cue_id=20;
  assert(a.plan(*w,at,id));
  assert(b.reservations.back().seconds==1.);
  assert(!exec.activate(2,id,token,id,id-1,false));
  assert(!exec.activate(1,id,token,id,id,false));
  assert(!exec.activate(2,id,token+1,id,id,false));
  assert(!exec.done(2,id,token,at));
  assert(exec.activate(2,id,token,id,id,false));
  assert(!q.valid(token)&&exec.reservedSources()==m);
  assert(!exec.done(2,id-1,token,at+1.));
  assert(!exec.done(2,id,token-1,at+1.));
  assert(!exec.done(1,id,token,at+1.));
  assert(!b.settle(w->evidence.key,"wrong",at+1.,Completion::Frontier));
  assert(exec.done(2,id,token,at+1.));
  assert(!exec.done(2,id,token,at+2.)&&!q.settle(*w,at+2.,Completion::Frontier));
  assert(exec.reservedSources().empty()&&b.observations(m)==0);
  assert(std::abs(b.gain(m)-std::ldexp(1.,-1-j))<1e-12);
  assert(b.reservations.back().settled==at+1.);
  auto check=[&](double t,double stamp){return b.eligible(m,a.o.key,"other",t,stamp,2.,Purpose::ConfirmPresence,false);};
  assert(check(at+4.99,at+4.99)==(j<2?"component_cooldown":"component_attempt_limit"));
  assert(check(at+5.,at+4.99)==(j<2?"capture_before_cooldown_end":"component_attempt_limit"));
  assert(check(at+5.,at+5.)==(j<2?"":"component_attempt_limit"));
  a.capture(at+4.99);assert(!a.take(at+5.));
 }
 a.capture(16.5);assert(!a.take(16.5)&&b.reservations.size()==3);
 // Merged reservations remain chargeable after a split.
 TargetKey other{"uav0","session",8};b.reconcile({a.o.key,other});
 assert(b.eligible({other},other,"v",18.,18.,2.,Purpose::ConfirmPresence,false)=="component_attempt_limit");
 assert(b.observations({other})==0);
 Case side;side.goal.review_view=true;auto view=side.take(1.5);assert(view);
 assert(side.plan(*view,1.5,30));
 assert(side.inbox.review_budget.reservations.front().seconds==2.);
 assert(side.replay.activate(2,30,view->token,30,30,false));
 assert(!side.replay.done(2,30,view->token,2.5));
 assert(!side.replay.done(2,30,view->token,3.499));
 assert(side.inbox.review_budget.observations(m)==0);
 assert(side.replay.done(2,30,view->token,3.5));
 assert(side.inbox.review_budget.observations(m)==1);
 // Rejection before activation and cancellation after handoff both retain charges.
 for(bool active:{false,true}){
  Case lost;auto v=lost.take(1.5);assert(v&&lost.plan(*v,1.5,40));
  if(active)assert(lost.replay.activate(2,40,v->token,40,40,false));
  assert(lost.replay.release(2,40,v->token)&&!lost.replay.release(2,40,v->token));
  assert(!lost.replay.done(2,40,v->token,2.5));
  auto& budget=lost.inbox.review_budget;
  assert(budget.reservations.size()==1&&budget.gain(m)==1.&&budget.observations(m)==0);
  assert(budget.eligible(m,lost.o.key,v->budget_version,2.,1.5,2.,Purpose::ConfirmPresence,false)=="evidence_already_reserved");
  assert(budget.eligible(m,lost.o.key,"v",2.,2.,2.,Purpose::ConfirmPresence,false,false,29.1,.1)=="component_route_budget");
 }
 Case rejected;auto denied=rejected.take(1.5);assert(denied&&rejected.plan(*denied,1.5,50));
 assert(!rejected.replay.activate(2,50,denied->token,50,50,true));
 assert(!rejected.replay.activate(2,50,denied->token,50,50,false));
 assert(!rejected.inbox.valid(denied->token)&&rejected.inbox.review_budget.gain(m)==1.);
 Case invalid;auto v=invalid.take(1.5);assert(v&&invalid.plan(*v,1.5,55));
 assert(invalid.replay.activate(2,55,v->token,55,55,false));
 invalid.o.visual="visually_confirmed";invalid.capture(1.6);
 assert(!invalid.replay.done(2,55,v->token,2.5));assert(!invalid.take(2.5));
 assert(invalid.inbox.review_budget.gain(m)==1.);
 Case busy;v=busy.take(1.5);assert(v&&busy.plan(*v,1.5,60));
 assert(busy.replay.activate(2,60,v->token,60,60,false));
 busy.capture(3.6);assert(busy.inbox.stats().pending==1&&!busy.take(3.6));
 assert(busy.replay.release(2,60,v->token));assert(busy.take(3.6));
 Case limited;v=limited.take(1.5);assert(v);
 limited.mission.duration_s=12.;assert(!limited.plan(*v,1.5,70));
 limited.mission.duration_s=180.;limited.mission.initial_energy_j=124.;
 assert(!limited.plan(*v,1.5,70));
 limited.mission.initial_energy_j=125.;assert(limited.plan(*v,1.5,70));
}
''')
