#pragma once
// Offline stopped-plan replay only. No control publisher or trajectory authority.
#include "static_guidance_events.hpp"
#include "static_mission_budget.hpp"

namespace racer_task {
class StaticRouteReplay {
 using Work=StaticGuidanceEvents::Work;
 struct Route {
  Work work;
  int selection,proposal;
  bool lateral,active=false;
  double arrived=-1.;
 };
 StaticGuidanceEvents& inbox;
 std::optional<Route> route;
public:
 explicit StaticRouteReplay(StaticGuidanceEvents& events):inbox(events){}
 std::set<TargetKey> reservedSources()const{
  return route&&route->active?route->work.members:std::set<TargetKey>{};
 }
 // The candidate must come from the planning result, never the last preview.
 bool plan(const Work& work,bool preview,int selection,int mapped_cue,const BearingDecision& decision,
           const BearingCandidate& goal,int proposal,StaticMissionBudget budget,
           double now,double motion_s,double distance){
  if(route||preview||!decision.changed||decision.selected!=goal.id||goal.id<0||
     proposal<0||mapped_cue<0||decision.cue_id!=mapped_cue||budget.observation_s!=1.||
     !inbox.current(work)||now<work.evidence.capture||now-work.evidence.capture>2.)return false;
  if(!goal.review_view)budget.observation_s=0.;
  if(!budget.allows(now,motion_s)||
     !inbox.reserveRoute(work.token,motion_s+budget.observation_s,distance))return false;
  route=Route{work,selection,proposal,goal.review_view};
  return true;
 }
 bool matches(int selection,int proposal,std::uint64_t token)const{
  return route&&route->selection==selection&&route->proposal==proposal&&route->work.token==token;
 }
 bool release(int selection,int proposal,std::uint64_t token){
  if(!matches(selection,proposal,token))return false;
  if(route->active)inbox.setExecutingSources({});
  else inbox.finish(token);
  route.reset();
  return true;
 }
 bool activate(int selection,int proposal,std::uint64_t token,int active,int applied,bool rejected){
  if(!matches(selection,proposal,token)||route->active)return false;
  if(rejected){release(selection,proposal,token);return false;}
  if(active!=proposal||applied!=active)return false;
  inbox.setExecutingSources(route->work.members);
  if(!inbox.finish(token)){
   inbox.setExecutingSources({});
   route.reset();
   return false;
  }
  route->active=true;
  return true;
 }
 bool done(int selection,int proposal,std::uint64_t token,double now){
  if(!matches(selection,proposal,token)||!route->active||!std::isfinite(now))return false;
  auto& r=*route;
  if(!inbox.refreshExecuting(r.work)){
   release(selection,proposal,token);
   return false;
  }
  if(r.arrived<0.)r.arrived=now;
  if(r.lateral&&now-r.arrived<1.)return false;
  using Completion=StaticReviewBudget::Completion;
  const bool charged=inbox.settle(r.work,now,r.lateral?Completion::Observation:Completion::Frontier);
  release(selection,proposal,token);
  return charged;
 }
};
}
