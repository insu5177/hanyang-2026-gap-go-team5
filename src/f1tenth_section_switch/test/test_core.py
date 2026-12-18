import math
import numpy as np
import pytest
from f1tenth_section_switch.core import (
    CameraReason, Command, Config, Evidence, LaneState, ScanView, Selector,
    braking_distance, clear_for, parse_lane_state, scan_view,
)

C = Config()


def view(walls, points=()):
    p = np.array(points,dtype=float).reshape(-1,2)
    return ScanView(True,walls,p[:,0],p[:,1])


def feed(s,t,walls=2,lane=False,x=0.,v=0.,lidar=Command(.8,math.radians(10)),camera=Command(.8,math.radians(-15)),points=()):
    s.on_scan(view(walls,points),t)
    if isinstance(lane, bool):
        lane = LaneState.BOTH if lane else LaneState.LOST
    s.on_lane(lane,t)
    s.on_odom(x,0.,v,t)
    if lidar is not None: s.on_cmd('lidar',lidar,t)
    if camera is not None: s.on_cmd('camera',camera,t)
    return s.tick(t)


def start(s):
    for t in np.arange(0.,.351,.05):
        o=feed(s,float(t))
    assert o.mode=='lidar' and o.speed==pytest.approx(.8)
    return o


def test_debounce_requires_new_samples():
    e=Evidence(.3); e.push(True,0.,.3); assert not e.confirmed()
    assert not e.fresh(.4,.3); e.push(True,.4,.3); assert not e.confirmed()
    for t in (.5,.6,.7): e.push(True,t,.3)
    assert e.confirmed()


def test_start_is_lidar_and_waits_for_evidence():
    s=Selector(); assert feed(s,0).speed==0
    for t in (.1,.2,.3): o=feed(s,t)
    assert o.mode=='lidar' and o.speed>0


def test_both_present_and_one_wall_retain_lidar():
    s=Selector(); start(s)
    for t in np.arange(.4,.801,.05): o=feed(s,float(t),walls=2,lane=True)
    assert o.mode=='lidar'
    for t in np.arange(.85,1.251,.05): o=feed(s,float(t),walls=1,lane=True)
    assert o.mode=='lidar' and o.speed>0


def test_lidar_to_camera_confirmed_only_and_smoothing():
    s=Selector(); start(s)
    for t in np.arange(.4,.651,.05):
        o=feed(s,float(t),walls=0,lane=True)
        assert o.mode=='lidar'
    old=o.steer
    o=feed(s,.7,walls=0,lane=True)
    assert o.mode=='camera' and o.state=='TRANSITION_CAMERA'
    assert o.speed<=.8*.8+1e-9
    assert abs(o.steer-old)<=math.radians(5)+1e-9
    for t in np.arange(.75,1.101,.05): o=feed(s,float(t),walls=0,lane=True)
    assert o.state=='RUN_CAMERA' and o.speed==pytest.approx(.8)


def test_camera_to_lidar_both_and_one_keep_camera():
    s=Selector(); start(s)
    for t in np.arange(.4,.751,.05): o=feed(s,float(t),walls=0,lane=True)
    assert o.mode=='camera'
    for t in np.arange(.8,1.201,.05): o=feed(s,float(t),walls=2,lane=True)
    assert o.mode=='camera'
    for t in np.arange(1.25,1.651,.05): o=feed(s,float(t),walls=1,lane=True)
    assert o.mode=='camera'
    for t in np.arange(1.7,2.101,.05): o=feed(s,float(t),walls=2,lane=False)
    assert o.mode=='lidar'


def test_recovery_speed_budget_braking_and_restart():
    s=Selector(); start(s)
    o=feed(s,.4,walls=0,lane=False,x=.02,v=.4)
    assert o.state=='RECOVERY' and o.speed<=.5
    x=.02
    for t in np.arange(.45,2.601,.05):
        x+=.025
        o=feed(s,float(t),walls=0,lane=False,x=x,v=.5)
        if o.state=='RECOVERY_STOP': break
    assert o.speed==0 and o.distance<1.
    assert o.distance+braking_distance(.5,C)>=1.
    t=float(t)
    for i in range(1,9): o=feed(s,t+i*.05,walls=0,lane=False,x=x,v=0.)
    assert o.speed==0
    t+=.4
    for i in range(1,9): o=feed(s,t+i*.05,walls=2,lane=False,x=x,v=0.)
    assert o.mode=='lidar' and o.speed>0


def test_flicker_does_not_reset_recovery():
    s=Selector(); start(s); feed(s,.4,walls=0,lane=False)
    loss=s.loss_at
    feed(s,.45,walls=2,lane=False)
    assert s.loss_at==loss
    feed(s,.5,walls=0,lane=False)
    assert s.loss_at==loss


def test_recovery_no_acceleration_from_low_speed():
    s=Selector()
    for t in np.arange(0.,.351,.05): o=feed(s,float(t),lidar=Command(.2,0.))
    o=feed(s,.4,walls=0,lane=False,lidar=Command(.2,0.))
    assert o.speed<=.2


def test_controller_zero_and_missing_command_stop():
    s=Selector(); start(s)
    o=feed(s,.4,walls=0,lane=False,lidar=Command(0.,0.)); assert o.speed==0
    s=Selector(); start(s)
    for t in np.arange(.4,.751,.05): o=feed(s,float(t),lidar=None)
    assert o.speed==0 and o.state=='WAIT_FRESH_COMMAND'


def test_stale_scan_and_estop():
    s=Selector(); start(s); assert s.tick(.8).speed==0
    s=Selector(); start(s); s.estop=True
    assert feed(s,.4).speed==0 and feed(s,.45).state=='ESTOP_LATCHED'


def test_odom_jump_latches():
    s=Selector(); start(s); assert feed(s,.4,x=10.).speed==0
    assert s.odom_fault


def test_guard_forward_obstacle_and_clearance():
    assert not clear_for(view(2,[(.75,0)]),0.,.5,C)
    assert clear_for(view(2,[(.75,.55)]),0.,.5,C)
    s=Selector(); start(s); o=feed(s,.4,points=[(.6,0.)]); assert o.speed==0


def scan_for(left=True,right=True,box=False):
    angles=np.radians(np.arange(-150,150.001,.5)); r=np.full(angles.size,4.)
    for i,a in enumerate(angles):
        sy=math.sin(a); sx=math.cos(a)
        if (left and sy>0) or (right and sy<0):
            d=.55/abs(sy)
            if d<4: r[i]=d
        if box and sx>0 and sy>0:
            # 0.30 x 0.30 m obstacle at x=.25..55, y=.35..65.
            near=max(.25/sx,.35/sy)
            far=min(.55/sx,.65/sy)
            if near<=far: r[i]=min(r[i],near)
    return r,angles[0],angles[1]-angles[0],.05,10.


@pytest.mark.parametrize('left,right,expected',[(True,True,2),(True,False,1),(False,False,0)])
def test_wall_detection(left,right,expected):
    v=scan_view(*scan_for(left,right),C); assert v.healthy and v.walls==expected


def test_small_box_not_wall():
    v=scan_view(*scan_for(False,False,True),C); assert v.healthy and v.walls==0


def test_bad_scan_not_clear_road():
    r,a,inc,lo,hi=scan_for(); r[:]=0
    assert not scan_view(r,a,inc,lo,hi,C).healthy
    r[:]=np.inf
    assert not scan_view(r,a,inc,lo,hi,C).healthy
    assert not scan_view(*scan_for()[:1],0.,0.,lo,hi,C).healthy


def test_camera_lane_status():
    assert parse_lane_state('BOTH_LANES | waypoints=12') == LaneState.BOTH
    assert parse_lane_state('ESTIMATED | waypoints=5') == LaneState.ESTIMATED
    assert parse_lane_state('NO_LANE | waypoints=0') == LaneState.LOST
    assert parse_lane_state('') is None


def test_duplicate_scan_does_not_confirm_or_replace_observation():
    selector = Selector()
    selector.on_scan(view(2), 1., stamp_ns=1_000_000_000)
    selector.on_scan(view(0), 1.3, stamp_ns=1_000_000_000)
    assert selector.scan.walls == 2
    assert not selector.wall.confirmed()
    assert not selector.wall.fresh(1.31, .30, ros_now_ns=1_310_000_000)


def test_previously_confirmed_wall_requires_new_confirmation_after_flicker():
    evidence = Evidence(.30)
    for t in (0., .1, .2, .3):
        evidence.push(2, t, .30)
    assert evidence.confirmed()
    evidence.push(0, .35, .30)
    evidence.push(2, .4, .30)
    assert not evidence.confirmed()
    for t in (.5, .6, .7):
        evidence.push(2, t, .30)
    assert evidence.confirmed()


def test_command_header_expiration_is_checked_again_at_use():
    selector = Selector()
    selector.on_cmd('lidar', Command(.8, 0.), 3., stamp_ns=2_800_000_000)
    assert selector.get_cmd('lidar', 3., ros_now_ns=3_000_000_000)
    assert selector.get_cmd('lidar', 3.06, ros_now_ns=3_060_000_000) is None


def test_single_wall_can_start_with_fresh_lidar_and_no_camera_command():
    selector = Selector()
    for t in (0., .1, .2, .3):
        result = feed(selector, t, walls=1, camera=None)
    assert result.mode == 'lidar'
    assert result.speed > 0


def test_open_start_uses_confirmed_camera_without_lidar_command():
    selector = Selector()
    for t in (0., .1, .2, .3):
        result = feed(selector, t, walls=0)
    assert result.state == 'WAIT_START_LIDAR'
    assert result.speed == 0
    for t in (.4, .5, .6, .7):
        result = feed(selector, t, walls=0, lane=True, lidar=None)
    assert result.mode == 'camera'
    assert result.speed > 0
    assert feed(selector, .75, walls=0, lane=True).mode == 'camera'


def test_no_positive_start_without_healthy_scan_and_command():
    selector = Selector()
    for t in (0., .1, .2, .3):
        feed(selector, t, walls=1, lidar=Command(0., 0.))
    assert not selector.started
    selector.on_scan(ScanView(False, 0, np.empty(0), np.empty(0)), .35)
    selector.on_cmd('lidar', Command(.8, 0.), .35)
    assert selector.tick(.35).state == 'SCAN_INVALID'
    assert not selector.started


@pytest.mark.parametrize('allow_estimated_entry', [False, True])
def test_estimated_lane_entry_is_configurable(allow_estimated_entry):
    selector = Selector(Config(allow_estimated_entry=allow_estimated_entry))
    start(selector)
    for t in (.4, .45, .5, .55, .6, .65, .7):
        result = feed(selector, t, walls=0, lane=LaneState.ESTIMATED)
    assert result.mode == ('camera' if allow_estimated_entry else 'lidar')


def test_estimated_lane_can_continue_in_camera_mode():
    selector = Selector()
    start(selector)
    for t in (.4, .5, .6, .7):
        result = feed(selector, t, walls=0, lane=True)
    assert result.mode == 'camera'
    result = feed(selector, .75, walls=0, lane=LaneState.ESTIMATED)
    assert result.mode == 'camera' and result.speed > 0


def test_transition_speed_factor_does_not_compound():
    selector = Selector()
    start(selector)
    for t in (.4, .5, .6, .7):
        result = feed(selector, t, walls=0, lane=True)
    assert result.speed == pytest.approx(.5 * .8)
    for t in (.75, .80, .85, .90, .95):
        result = feed(selector, t, walls=0, lane=True)
        assert result.mode == 'camera'
        assert result.speed == pytest.approx(.5 * .8)
    assert feed(selector, 1.01, walls=0, lane=True).speed == pytest.approx(.8)


@pytest.mark.parametrize(
    'command, stop_state',
    [(None, 'WAIT_FRESH_COMMAND'),
     (Command(float('nan'), 0.), 'WAIT_FRESH_COMMAND'),
     (Command(.8, float('nan')), 'WAIT_FRESH_COMMAND'),
     (Command(0., 0.), 'CONTROLLER_STOP')],
)
def test_recovery_stops_when_active_command_is_lost_invalid_or_zero(command, stop_state):
    selector = Selector()
    start(selector)
    result = feed(selector, .4, walls=0)
    assert result.state == 'RECOVERY' and result.speed > 0
    for t in (.45, .5, .55, .6, .65, .7):
        result = feed(selector, t, walls=0, lidar=command)
    assert result.state == stop_state
    assert result.speed == 0
    result = feed(selector, .75, walls=0)
    assert result.state == 'RECOVERY_STOP' and result.speed == 0
    for t in (.8, .9, 1., 1.1):
        result = feed(selector, t)
    assert result.state == 'RUN_LIDAR' and result.speed > 0


@pytest.mark.parametrize('candidate_speed', [.20, .80])
def test_recovery_rate_and_steering_range_relative_to_previous_command(candidate_speed):
    selector = Selector()
    for t in (0., .1, .2, .3, .35, .4, .45):
        result = feed(selector, t, lidar=Command(.8, .30))
    baseline = result.steer
    assert baseline == pytest.approx(.30)
    prev_speed = result.speed
    speeds = {}
    for index in range(1, 73):
        distance = index * .01
        result = feed(
            selector, .45 + index * .05, walls=0, x=distance, v=.20,
            lidar=Command(candidate_speed, -.30),
        )
        assert result.state == 'RECOVERY'
        assert result.speed <= prev_speed
        assert abs(result.steer - baseline) <= math.radians(10.) + 1e-9
        prev_speed = result.speed
        speeds[index] = result.speed
    assert speeds[60] == pytest.approx(min(candidate_speed, .5))
    assert speeds[61] < speeds[60]
    assert speeds[72] < speeds[61]


def test_scan_and_lane_disconnect_are_not_perception_loss():
    selector = Selector()
    start(selector)
    for t in (.4, .5, .6, .7):
        selector.on_lane(LaneState.LOST, t)
        selector.on_odom(0., 0., 0., t)
        selector.on_cmd('lidar', Command(.8, 0.), t)
        result = selector.tick(t)
    assert result.state == 'SCAN_STALE' and result.speed == 0

    selector = Selector()
    start(selector)
    for t in (.4, .5, .6, .7):
        selector.on_scan(view(0), t)
        selector.on_odom(0., 0., 0., t)
        selector.on_cmd('lidar', Command(.8, 0.), t)
        result = selector.tick(t)
    assert result.state == 'LANE_STALE' and result.speed == 0


def test_hardware_and_odom_faults_latch_across_good_inputs():
    selector = Selector()
    start(selector)
    selector.hardware_fault = 'vesc_fault_7'
    result = feed(selector, .4)
    assert result.state == 'HARDWARE_FAULT_LATCHED' and result.speed == 0

    selector = Selector()
    start(selector)
    result = feed(selector, .4, x=10.)
    assert result.state == 'ODOM_FAULT_LATCHED' and result.speed == 0
    result = feed(selector, .45)
    assert result.state == 'ODOM_FAULT_LATCHED' and result.speed == 0


def test_camera_loss_stops_before_confirmed_handoff_to_lidar():
    selector = Selector()
    start(selector)
    for t in (.4, .5, .6, .7):
        result = feed(selector, t, walls=0, lane=True)
    assert result.mode == 'camera'
    for t in (.75, .8, .85, .9, .95, 1., 1.05):
        result = feed(selector, t, walls=2, camera=Command(0., 0.))
        assert result.speed == 0
    assert result.mode == 'lidar'
    assert feed(selector, 1.1, walls=2, camera=Command(0., 0.)).speed > 0


def test_unsafe_intermediate_steering_can_only_adjust_at_a_stop():
    selector = Selector()
    for t in (0., .1, .2, .3, .35):
        result = feed(selector, t, lidar=Command(.8, 0.))
    assert result.speed > 0
    result = feed(selector, .4, v=.2, lidar=Command(.8, .35), points=[(.83, -.21)])
    assert result.state == 'COLLISION_GUARD' and result.speed == 0
    assert result.steer == 0
    result = feed(selector, .45, lidar=Command(.8, .35), points=[(.83, -.21)])
    assert result.state == 'COLLISION_GUARD' and result.speed == 0
    assert 0 < result.steer <= math.radians(5.)


def test_lidar_only_open_start_after_brief_backward_roll():
    selector = Selector(Config(allow_lidar_without_camera=True))
    for t in (0., .1, .2, .31):
        selector.on_odom(0., 0., -.10 if t == 0. else 0., t)
        selector.on_scan(view(0), t)
        selector.on_cmd('lidar', Command(.5, 0.), t)
        result = selector.tick(t)
    assert not selector.odom_fault
    assert result.state == 'RUN_LIDAR' and result.speed == .5

@pytest.mark.parametrize(('hybrid', 'gap_age', 'points', 'expected'), [
    (Command(.83, 0.), .05, (), 'RUN_LIDAR'),
    (Command(0., 0.), .05, (), 'WAIT_START_LIDAR'),
    (Command(.83, 0.), .26, (), 'WAIT_START_LIDAR'),
    (Command(.83, 0.), .05, ((.40, 0.),), 'COLLISION_GUARD'),
])
def test_camera_track_gap_start_requires_fresh_clear_path(hybrid, gap_age, points, expected):
    selector = Selector(Config(camera_track=True, allow_lidar_without_camera=True))
    for time in (1., 1.1, 1.2, 1.3):
        selector.on_scan(view(2, points), time)
        selector.on_odom(0., 0., 0., time)
    now = 1.3
    selector.on_camera(CameraReason.NO_LANE, LaneState.LOST, None, now)
    selector.on_cmd('lidar', hybrid, now - (.27 if hybrid.speed else 0.))
    selector.on_cmd('gap', Command(.85, 0.), now - gap_age)
    result = selector.tick(now)
    assert result.state == expected
    assert result.speed == (.8 if expected == 'RUN_LIDAR' else 0.)
