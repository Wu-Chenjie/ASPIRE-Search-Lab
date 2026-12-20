"""Projection stride is the sampling density knob for narrow obstacle coverage."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'src'),str(ROOT/'src/annual_planner/src')]
import numpy as np
import pytest
from aspire_camera.depth_projection import project_depth, SENSOR_TRANSLATION
from core.exploration.voxel_mapping import VoxelMap

K=np.array([[320.,0.,160.],[0.,320.,120.],[0.,0.,1.]])

def frame(value=1.):
    return np.full((240,320),value,np.float32)

def test_finer_stride_projects_every_pixel_it_samples():
    coarse,_=project_depth(frame(),K,stride=8)
    fine,_=project_depth(frame(),K,stride=4)
    assert len(coarse)==30*40 and len(fine)==60*80


def test_narrow_obstacle_missed_at_stride_8_is_kept_at_stride_4():
    image=frame(0.)
    image[:,4:6]=1.
    missed,_=project_depth(image,K,stride=8)
    kept,hits=project_depth(image,K,stride=4)
    assert len(missed)==0
    assert len(kept)==60 and hits.all()
    # The narrow strip keeps its measured lateral offset instead of being clamped away.
    assert np.allclose(kept[:,1],(160-4)/320) and np.allclose(kept[:,0],1.)


@pytest.mark.parametrize('stride',[0,-4,2.5,None])
def test_invalid_stride_is_refused(stride):
    with pytest.raises(ValueError):
        project_depth(frame(),K,stride=stride)


def _sweep_bar(width, height, stride, bar_px, phase, distance, resolution=0.3):
    wall_depth_m = 4.4
    depth = np.full((height, width), wall_depth_m, np.float32)
    bar = np.zeros_like(depth, dtype=bool)
    left = width // 2 + phase
    bar[:, left:left + bar_px] = True
    depth[bar] = distance
    focal = width * 0.866
    k = np.array([[focal, 0., width / 2 - .5],
                  [0., focal, height / 2 - .5],
                  [0., 0., 1.]])
    points, hits = project_depth(depth, k, stride=stride)
    voxel = VoxelMap(np.array([[-4., -6., -1.], [8., 6., 4.5]]), resolution=resolution)
    origin = np.asarray(SENSOR_TRANSLATION)
    cells, values = voxel.integrate(origin, points + origin, hits)
    occupied = cells[values == 1]
    bar_layer = voxel.indices(origin + [distance, 0., 0.])[0]
    bar_pixels = bar[::stride, ::stride].ravel()
    wall_depth = points[hits & ~bar_pixels, 0]
    return dict(
        samples=len(points),
        obstacle_samples=int(np.count_nonzero(hits & bar_pixels)),
        obstacle_cells=int(np.count_nonzero(occupied[:, 0] == bar_layer)),
        wall_hits=len(wall_depth),
        wall_range_p95_error_m=float(np.quantile(np.abs(wall_depth - wall_depth_m), .95)),
    )


def test_four_metre_bar_changes_depth_and_mapper_occupancy_only_when_sampled():
    args = dict(width=320, height=240, phase=1, distance=4.)
    control = _sweep_bar(stride=4, bar_px=0, **args)
    missed = _sweep_bar(stride=8, bar_px=4, **args)
    detected = _sweep_bar(stride=4, bar_px=4, **args)
    assert control['obstacle_cells'] == missed['obstacle_cells'] == 0
    assert detected['obstacle_cells'] > 0
    assert 0 < detected['wall_hits'] < detected['samples'] - detected['obstacle_samples']
    assert detected['wall_range_p95_error_m'] < 1e-6
