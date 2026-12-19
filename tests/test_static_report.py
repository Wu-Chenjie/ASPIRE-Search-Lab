"""Static report selection never supplies a position to association or visibility."""
import numpy as np
from aspire_camera.poses import PoseHistory
from person_search.presence import PresenceTracker
from person_search.registry_evidence import RegistryEvidence
from person_search.surface import localize_surfaces, rank_static_surfaces
from test_surface_components import sample, K, T
from test_native_static_events import compile_run


def test_single_capture_pose_rank_preserves_current_and_identity_packets():
    tracker=PresenceTracker()
    wire=RegistryEvidence(session='static')
    d,depth=sample()
    depth.fill(2.)
    history=PoseHistory()
    variances={}
    for ns in (1_000_000_000,1_400_000_000):
        for delta,yaw in ((-50_000_000,.01),(50_000_000,.03)):
            history.add((ns+delta)*1e-9,[0.,0.,1.5],[0.,0.,0.,1.])
            variances[ns+delta]=np.array([.01,.01,.04,.0001,.0001,yaw])
        t=ns*1e-9
        tracker.observe_rgb([d],ns,320,240,t+.06)
        rows,_=localize_surfaces([d],depth if ns==1_000_000_000 else depth-.15,K,T)
        rank_static_surfaces(rows,history,variances,ns)
        wire.capture(tracker,ns,rows,t+.06)
        packet=wire.batch(tracker,ns,t+.06)
        obs=packet['observations'][0]
        if ns==1_000_000_000:assert 'static_rank_m' not in obs
    x,y,z=np.array(rows[0]['xyz'])-[0,0,1.5]
    J=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    measurement=np.array(rows[0]['quality']['measurement_proxy_covariance_m2'])
    expected=measurement+np.diag([.01,.01,.04])+J@np.diag([.0001,.0001,.02])@J.T
    assert np.isclose(obs['static_rank_m'],3*np.sqrt(np.linalg.eigvalsh(expected)[-1]))
    assert obs['static_rank_m']>.4>=obs['radius_m']>obs['identity_radius_m']
    assert obs['px']==obs['ix'] and obs['has_position']
    assert wire.last_qualified[1]['radius_m']==obs['radius_m']


def test_pose_ranking_never_admits_a_rejected_surface():
    tracker=PresenceTracker()
    wire=RegistryEvidence(session='rejected')
    d,depth=sample()
    history=PoseHistory()
    variances={}
    for ns in (1_000_000_000,1_400_000_000):
        t=ns*1e-9
        history.add(t,[0.,0.,1.5],[0.,0.,0.,1.])
        variances[ns]=np.full(6,.001)
        tracker.observe_rgb([d],ns,320,240,t+.01)
        rows,_=localize_surfaces([d],depth,K,T)
        rank_static_surfaces(rows,history,variances,ns)
        assert 'static_rank_m' in rows[0]['quality']
        wire.capture(tracker,ns,rows,t+.01)
        obs=wire.batch(tracker,ns,t+.01)['observations'][0]
        assert not obs['has_position'] and 'static_rank_m' not in obs
    assert tracker.at(1).localization_reasons==['modelled_uncertainty_too_large']
    assert not wire.last_qualified


def test_rank_requires_same_depth_time_and_two_measured_variance_endpoints():
    d,depth=sample()
    history=PoseHistory()
    for t in [1.,1.1,1.4]:history.add(t,[0,0,0],[0,0,0,1])
    variances={int(t*1e9):np.full(6,1e-6) for t in (1.,1.1,1.4)}
    for t,skew in [(0.99,0.),(1.05,.01),(1.2,0.),(1.41,0.)]:
        rows,_=localize_surfaces([d],depth,K,T,registration_quality=dict(skew_s=skew))
        rank_static_surfaces(rows,history,variances,round(t*1e9))
        assert 'static_rank_m' not in rows[0]['quality']
    rows,_=localize_surfaces([d],depth,K,T)
    rank_static_surfaces(rows,history,{1_000_000_000:variances[1_000_000_000]},1_050_000_000)
    assert 'static_rank_m' not in rows[0]['quality']
    rank_static_surfaces(rows,history,variances,1_000_000_000)
    q=rows[0]['quality']
    assert q['static_rank_m']>=3*np.sqrt(np.linalg.eigvalsh(q['covariance_m2'])[-1])


def test_native_report_is_atomic_source_scoped_and_independent_of_live_anchor(tmp_path):
    compile_run(tmp_path,r'''#include "target_protocol.hpp"
#include <cassert>
using namespace racer_task;
int main(){
 TargetRegistry r;TargetObservation o;o.key={"uav0","s",1};o.frame_version="v1";
 o.first=1.;o.localization="reliable";o.has_position=true;o.has_surface_quality=true;
 o.calibration_id="sensor";o.support_pixels=60;
 auto add=[&](double t,double x,double radius,double rank){
  o.sequence++;o.capture=t;o.position={x,0.,1.};o.observation_id="obs"+std::to_string(o.sequence);
  o.radius=radius;o.static_rank=rank;assert(r.ingest(o,t).accepted);
 };
 add(1.,4.,.21,1.2);add(2.,2.,.34,.51);add(3.,3.,.19,.56);
 const auto&rec=r.records.at(o.key);
 assert(rec.anchor_time==3.&&rec.anchor[0]==3.&&rec.anchor_radius==.19);
 auto report=[&](){auto tree=parseTargetTree(targetRegistryJSON(r,4.,0));
  return tree.get_child("source_records").front().second.get_child("static_report");};
 auto p=report();assert(p.get<double>("capture_time_s")==2.&&p.get<double>("radius_m")==.34);
 assert(p.get<double>("rank_m")==.51&&p.get<std::string>("observation_id")=="obs2");
 assert(p.get_child("xyz").front().second.get_value<double>()==2.&&p.get<int>("support_pixels")==60);
 o.has_surface_quality=false;add(3.1,2.2,.2,.51);assert(report().get<double>("capture_time_s")==2.);
 o.has_surface_quality=true;o.support_pixels=61;add(3.2,2.3,.21,.51);
 assert(report().get<double>("capture_time_s")==3.2);
 o.static_rank=.1;assert(!r.ingest(o,3.2).accepted);
 assert(report().get<double>("rank_m")==.51);
 o.frame_version="v2";add(3.3,3.,.32,.9);assert(report().get<double>("capture_time_s")==3.3);
 o.clock_domain="other";o.has_position=false;o.localization="unknown";o.static_rank=0.;o.sequence++;
 o.capture=3.4;o.observation_id="next";assert(r.ingest(o,3.4).accepted);
 assert(!rec.has_anchor&&!rec.report.rank);
 o.key.counter=2;o.first=3.5;o.has_surface_quality=false;o.has_position=true;o.localization="reliable";
 add(3.5,2.,.2,.55);assert(!rec.report.rank);
 assert(r.records.at(o.key).report.rank==.55);
 o.sequence++;o.observation_id="no-range";o.has_position=false;o.localization="unknown";
 assert(!r.ingest(o,3.6).accepted);
 assert(r.records.at(o.key).report.rank==.55);
}
''')
