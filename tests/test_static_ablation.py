import json
from pathlib import Path
import subprocess

import numpy as np
import pytest

from aspire_planning.static_pair import prepare_pair
from tools.racer_ros2.configuration import static_event_parameters
from tools.scenarios.flyable import reachable, surface_cells

ROOT = Path(__file__).resolve().parents[1]


def test_review_modes_share_detector_and_runtime():
    runtime = dict(fleet_starts=[[0,0,2]], confirmation_mode='registry',
                   stop_and_plan=True, execution_safety=True)
    settings = json.loads((ROOT/'docs/STATIC-SETTINGS.validation.json').read_text())
    for mode in ('unlimited', 'fixed', 'bounded'):
        pair = prepare_pair(runtime, dict(settings, static_review_policy=mode))
        for arm, config in pair.items():
            params = static_event_parameters(dict(config, starts=runtime['fleet_starts']))
            assert params['search.static_review_policy'] == mode
            assert params['search.static_event_replan'] == (arm == 'guided')
        assert pair['guided']['static_pair']['common_runtime_sha256'] == pair['baseline']['static_pair']['common_runtime_sha256']
    with pytest.raises(ValueError):
        prepare_pair(runtime, dict(settings, static_review_policy='other'))


def test_observation_budget_distinguishes_execution_and_reservation(tmp_path):
    binary = tmp_path/'test'
    subprocess.run(['c++','-std=c++17','-I',str(ROOT/'tools/flight/overlays'),'-x','c++','-','-o',str(binary)],
                   check=True, text=True, input=r"""
#include "static_review_budget.hpp"
#include <cassert>
using namespace racer_task;
int main(){
  TargetKey key{}; std::set<TargetKey> members{key};
  for(std::string mode:{"unlimited","fixed","bounded"}){
    StaticReviewBudget b; b.policy=mode;
    auto check=[&](double now){return b.eligible(members,key,"new",now,now,2.,
        StaticReviewBudget::Purpose::ConfirmPresence,false);};
    for(int i=0;i<3;i++) b.reserve(members,key,std::to_string(i),i);
    assert(check(3).empty()&&b.gain(members)==1.);
    b.observed(key,"0",3.); b.observed(key,"0",4.);
    assert(b.observations(members)==1);
    assert(b.gain(members)==(mode=="bounded"?.5:1.));
    assert((check(4)=="component_cooldown")==(mode=="bounded"));
    assert(check(7).empty());
    assert(b.route(key,"0",31.,7.)==(mode!="bounded"));
    b.observed(key,"1",8.); b.observed(key,"2",13.);
    assert(check(19).empty()==(mode=="unlimited"));
    assert(!b.eligible(members,key,"new",20.,0.,2.,StaticReviewBudget::Purpose::ConfirmPresence,false).empty());
  }
}
""")
    subprocess.run([binary],check=True)


def test_reference_mask_excludes_sealed_space():
    runtime = dict(bounds=[[0,0,0],[6,6,3]],racer_flight_limits=[.7,2.5],fleet_starts=[[1.5,2.,1.5]])
    triangles=np.array([[[3.,0,0],[3.,6,0],[3.,6,3]],[[3.,0,0],[3.,6,3],[3.,0,3]]])
    cells=surface_cells(triangles,np.zeros(3),np.array([20,20,10]),.3)
    mask=reachable(runtime,cells)
    assert mask[5,6,5] and not mask[10:].any()
