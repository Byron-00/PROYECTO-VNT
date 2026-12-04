"""Four-car experiment bookkeeping; no ROS or simulator imports."""
import math
import time

HEADING = math.radians(88.0)
BLUE_START = (1.233786405371627, 13.641307180783134)
NAMES = ('blue', 'orange', 'green', 'purple')


def formation():
    c, s = math.cos(HEADING), math.sin(HEADING)
    first = math.sqrt(25.0 - .9**2)
    poses = [(*BLUE_START, HEADING)]
    for i in range(3):
        d = first + 5.0*i
        poses.append((BLUE_START[0]+d*c-.9*s,
                      BLUE_START[1]+d*s+.9*c, HEADING))
    return poses


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LapCounter:
    def __init__(self, start, initial_position=None):
        self.start = start
        self.previous = start[:2] if initial_position is None else initial_position
        self.distance = 0.0
        self.armed = False
        self.started = None
        self.wall_started = None
        self.laps = []

    def update(self, pose, now, wall):
        if len(self.laps) >= 10:
            return None
        x, y, yaw = pose
        xp, yp = self.previous
        step = math.hypot(x-xp, y-yp)
        if step > 3.0:
            raise ValueError('Position jump: lap evidence invalid')
        self.previous = (x, y)
        self.distance += step
        x0, y0, yaw0 = self.start
        c, s = math.cos(yaw0), math.sin(yaw0)
        before = (xp-x0)*c+(yp-y0)*s
        after = (x-x0)*c+(y-y0)*s
        lateral = -(x-x0)*s+(y-y0)*c
        if self.started is None and step > .001:
            self.started, self.wall_started = now, wall
        if math.hypot(x-x0, y-y0) > 8.0:
            self.armed = True
        if (self.armed and self.started is not None and self.distance > 100.0
                and now-self.started > 10.0 and before < 0 <= after
                and abs(lateral) < 2.0 and abs(wrap(yaw-yaw0)) < .9):
            result = {'lap': len(self.laps)+1, 'simulation_seconds': now-self.started,
                      'wall_seconds': wall-self.wall_started}
            self.laps.append(result)
            self.started, self.wall_started = now, wall
            self.distance, self.armed = 0.0, False
            return result
        return None


class RaceState:
    def __init__(self, check_pass=False):
        self.initial = formation()
        self.poses = list(self.initial)
        self.speeds = [0.0]*4
        self.laps = [LapCounter(self.initial[0], initial_position=p[:2]) for p in self.initial]
        self.started = False
        self.finished = False
        self.phase = 'WAITING'
        self.reason = ''
        self.now = 0.0
        self.passed = [False]*3
        self.pass_times = [None]*3
        self.hold_since = None
        self.normal_since = None
        self.check_pass = check_pass
        self.events = []
        self.collisions = [False]*4
        self.normal_order = {}
        self.stalled_since = [None]*4

    def event(self, kind, **fields):
        value = {'simulation_seconds': self.now, 'event': kind, **fields}
        self.events.append(value)
        return value

    def start(self):
        if self.started or self.finished:
            return False
        self.started = True
        self.phase = 'PASS'
        self.event('START', separation_m=5.0)
        return True

    def fail(self, reason):
        if not self.finished:
            self.phase, self.reason, self.finished = 'FAILED', reason, True
            self.event('FAILED', reason=reason)

    def update(self, poses, speeds, collisions, now, wall):
        self.poses, self.speeds, self.now = poses, speeds, now
        self.collisions = [a or bool(b) for a,b in zip(self.collisions, collisions)]
        if any(self.collisions):
            self.fail('COLLISION: '+','.join(NAMES[i] for i,v in enumerate(self.collisions) if v))
            return
        if not self.started or self.finished:
            return
        for i,speed in enumerate(speeds):
            if speed < .1:
                if self.stalled_since[i] is None:
                    self.stalled_since[i] = now
                elif now-self.stalled_since[i] > 30.0:
                    self.fail('STALLED_FOR_30_SIM_SECONDS: '+NAMES[i])
                    return
            else:
                self.stalled_since[i] = None
        for i, (counter, pose) in enumerate(zip(self.laps, poses)):
            try:
                lap = counter.update(pose, now, wall)
            except ValueError as exc:
                self.fail(str(exc))
                return
            if lap:
                self.event('LAP', car=NAMES[i], **lap)
        if self.phase == 'PASS':
            c, s = math.cos(HEADING), math.sin(HEADING)
            bx, by, _ = poses[0]
            ahead = [(bx-x)*c+(by-y)*s for x,y,_ in poses[1:]]
            for i, advantage in enumerate(ahead):
                if advantage > 1.8 and not self.passed[i]:
                    self.passed[i], self.pass_times[i] = True, now
                    self.event('OVERTAKE', opponent=NAMES[i+1], advantage_m=advantage)
            if all(a > 1.8 for a in ahead):
                if self.hold_since is None:
                    self.hold_since = now
                if now-self.hold_since >= .25:
                    self.phase, self.normal_since = 'NORMAL', now
                    self.event('ALL_THREE_PASSED')
            else:
                self.hold_since = None
            progress = (bx-self.initial[0][0])*c+(by-self.initial[0][1])*s
            if self.phase == 'PASS' and (progress > 35.0 or now > 30.0):
                self.fail('INITIAL_PASS_LIMIT: not all three overtakes confirmed')
        elif self.phase == 'NORMAL':
            # A local order reversal with aligned headings is an additional pass.
            for i in range(4):
                for j in range(i+1,4):
                    a,b = poses[i],poses[j]
                    dx,dy = b[0]-a[0],b[1]-a[1]
                    key = (i,j)
                    if math.hypot(dx,dy)>10 or abs(wrap(b[2]-a[2]))>.55:
                        self.normal_order.pop(key,None)
                        continue
                    yaw = a[2]+wrap(b[2]-a[2])/2
                    longitudinal = dx*math.cos(yaw)+dy*math.sin(yaw)
                    sign = 1 if longitudinal>1.0 else (-1 if longitudinal < -1.0 else 0)
                    if sign:
                        old = self.normal_order.get(key)
                        if old is not None and old != sign:
                            self.fail('ADDITIONAL_OVERTAKE: '+NAMES[i]+'/'+NAMES[j])
                            return
                        self.normal_order[key] = sign
            if self.check_pass and now-self.normal_since >= 2.0:
                self.phase, self.finished = 'CHECK_PASS_OK', True
                self.event('CHECK_PASS_OK')
            elif all(len(c.laps) >= 10 for c in self.laps):
                self.phase, self.finished = 'COMPLETE', True
                self.event('TEN_LAPS_ALL_FOUR')
        if now > 6000:
            self.fail('SIMULATION_TIMEOUT')

    def speed_limit(self, car, request, normal_speed):
        if not self.started or self.finished:
            return 0.0
        allowed = min(max(float(request),0.0), normal_speed)
        if self.phase != 'NORMAL':
            return allowed
        x,y,yaw = self.poses[car]
        for j, (ox,oy,oyaw) in enumerate(self.poses):
            if j == car:
                continue
            dx,dy = ox-x,oy-y
            forward = dx*math.cos(yaw)+dy*math.sin(yaw)
            lateral = -dx*math.sin(yaw)+dy*math.cos(yaw)
            if 0 < forward < 14 and abs(lateral)<1.5 and abs(wrap(oyaw-yaw))<.9:
                gap = max(forward-.58,0.0)
                target = 3.0+.4*self.speeds[car]
                following = max(0.0,self.speeds[j]+.65*(gap-target))
                braking = math.sqrt(2*4.0*max(gap-1.2,0.0))
                allowed = min(allowed,following,braking)
                if gap <= 1.2:
                    allowed = 0.0
        return allowed

    def summary(self):
        return {'phase':self.phase,'reason':self.reason,
                'simulation_seconds':self.now,'overtakes':self.passed,
                'pass_times':self.pass_times,'collisions':self.collisions,
                'cars':{name:{'laps':len(c.laps),'lap_times':c.laps,
                             'current_lap_simulation_seconds':max(0.,self.now-c.started) if c.started is not None and len(c.laps)<10 else 0.,
                             'current_lap_wall_seconds':max(0.,time.monotonic()-c.wall_started) if c.wall_started is not None and len(c.laps)<10 else 0.}
                        for name,c in zip(NAMES,self.laps)},
                'full_race_success':self.phase=='COMPLETE'}
