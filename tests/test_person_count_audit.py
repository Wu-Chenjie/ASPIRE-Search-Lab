"""Independent evaluation must not count duplicate track IDs as extra people."""
import json
from tools.flight.audits.evaluate import evaluate


def test_one_person_two_matching_tracks_is_a_duplicate_not_two_people(tmp_path):
    result = dict(negative=False, wall_s=20, error=None, cleanup={}, scope='test fixture',
                  estimated_path_m=3, max_estimated_height_m=2)
    (tmp_path/'result.json').write_text(json.dumps(result))
    (tmp_path/'evaluation-truth.json').write_text(json.dumps(dict(person=[4,0,0])))
    tracks = [dict(id=i, xyz=xyz, state='confirmed') for i,xyz in
              [(1,[4,0,1]), (2,[4.1,0,1.5]), (3,[0,3,1])]]
    (tmp_path/'telemetry.jsonl').write_text(json.dumps(dict(kind='tracks',wall_s=10,data=dict(tracks=tracks)))+'\n')
    report=evaluate(tmp_path)
    assert report['confirmed_people']==1
    assert report['matched_person_tracks']==2
    assert report['duplicate_confirmed_tracks']==1
    assert report['false_confirmed_tracks']==1
    (tmp_path/'evaluation-truth.json').write_text(json.dumps(dict(person=None)))
    report=evaluate(tmp_path)
    assert report['confirmed_people']==0
    assert report['matched_person_tracks']==report['duplicate_confirmed_tracks']==0
    assert report['false_confirmed_tracks']==3


def test_evaluate_handles_unlocalized_tracks_and_multi_person_heights(tmp_path):
    result = dict(negative=False, wall_s=15, error=None, cleanup={}, scope='test fixture',
                  confirmation_mode='registry', estimated_path_m=2, max_estimated_height_m=2)
    (tmp_path / 'result.json').write_text(json.dumps(result))
    (tmp_path / 'evaluation-truth.json').write_text(json.dumps(dict(people=[
        dict(id='p1', position=[4, 0, 0], height=1.7),
        dict(id='p2', position=[4, 0, 3.6], height=1.7),
    ])))
    tracks = [
        dict(id=1, xyz=None, state='confirmed'),
        dict(id=2, xyz=[4.0, 0.1, 4.2], state='confirmed'),
    ]
    rows = [
        dict(kind='tracks', wall_s=10, data=dict(schema_version=2, tracks=[
            dict(id=2, visual_state='visually_confirmed', localization_state='localized'),
        ], counts=dict(local_visual_track_records=1, reliable_localizations_current=1,
                       same_frame_duplicates_suppressed_total=0))),
        dict(kind='tracks', wall_s=11, data=dict(tracks=tracks)),
    ]
    (tmp_path / 'telemetry.jsonl').write_text('\n'.join(map(json.dumps, rows)) + '\n')
    report = evaluate(tmp_path)
    assert report['evaluator_ground_truth_people_total'] == 2
    assert report['confirmation_policy'] == 'registry'
    assert report['mission_completed'] is False
    assert report['return_completed_wall_s'] is None
    result['mission_completed'] = True
    (tmp_path / 'result.json').write_text(json.dumps(result))
    rows.append(dict(kind='return_completed', wall_s=42.5, data=dict(reason='home_pose_and_execution_complete', sim_s=40.)))
    (tmp_path / 'telemetry.jsonl').write_text('\n'.join(map(json.dumps, rows)) + '\n')
    report = evaluate(tmp_path)
    assert report['mission_completed'] is True
    assert report['return_completed_wall_s'] == 42.5
