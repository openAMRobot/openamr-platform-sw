"""
A planner failure must stop the base before any recovery runs (platform-sw#251).

Bench session 15 Dec 2026, test C4: the planner reported "no valid path", the
tree waited 2 s and cleared the costmap inside the planner's own RecoveryNode,
and FollowPath stayed active the whole time. The base drove on at 0.17 to
0.20 m/s along the path the planner had just rejected.

PipelineSequence halts its other children only when one of them fails. So the
planner branch must fail straight away: no RecoveryNode, Wait or costmap clear
between the planner and NavigateWithReplanning.

Statically parses the XML, no ROS graph needed.
"""
import os
import xml.etree.ElementTree as ET

_BT_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'behavior_trees')

_PLANNERS = {
    'navigate_to_pose.xml': 'ComputePathToPose',
    'navigate_through_poses.xml': 'ComputePathThroughPoses',
}
_KEEPS_THE_PATH_ALIVE = ('RecoveryNode', 'Wait', 'ClearCostmapAroundRobot', 'ClearEntireCostmap')


def _pipeline(filename):
    root = ET.parse(os.path.join(_BT_DIR, filename)).getroot()
    pipeline = root.find(".//PipelineSequence[@name='NavigateWithReplanning']")
    assert pipeline is not None, f'{filename} has no NavigateWithReplanning PipelineSequence'
    return pipeline


def _planner_branch(filename):
    planner = _PLANNERS[filename]
    branches = [child for child in _pipeline(filename) if child.find(f'.//{planner}') is not None]
    assert len(branches) == 1, f'{filename}: expected one planner branch, found {len(branches)}'
    return branches[0]


def test_the_planner_branch_has_no_inline_recovery():
    for filename in _PLANNERS:
        branch = _planner_branch(filename)
        for tag in _KEEPS_THE_PATH_ALIVE:
            found = [node.get('name') or tag for node in branch.iter(tag)]
            assert found == [], (
                f'{filename}: {found} sits between the planner and NavigateWithReplanning. '
                'It runs while FollowPath is still active, so the base keeps driving on a '
                'path the planner has rejected (#251)')


def test_follow_path_comes_after_the_planner_in_the_same_pipeline():
    # The halt reaches FollowPath only if both are children of the same PipelineSequence.
    for filename, planner in _PLANNERS.items():
        children = list(_pipeline(filename))
        planner_at = [i for i, c in enumerate(children) if c.find(f'.//{planner}') is not None]
        follow_at = [i for i, c in enumerate(children) if c.find('.//FollowPath') is not None]
        assert len(planner_at) == 1 and len(follow_at) == 1, filename
        assert planner_at[0] < follow_at[0], filename


def test_the_outer_recovery_still_covers_planner_failures():
    # Recovery is not removed, only moved behind the halt.
    for filename in _PLANNERS:
        root = ET.parse(os.path.join(_BT_DIR, filename)).getroot()
        outer = root.find(".//RecoveryNode[@name='NavigateRecovery']")
        assert outer is not None, filename
        recovery = list(outer)[1]
        assert recovery.find('.//WouldAPlannerRecoveryHelp') is not None, filename
        assert recovery.find(".//RoundRobin[@name='RecoveryActions']") is not None, filename
