# -*- coding: utf-8 -*-
"""把 main.c 的 App_Axis / Chassis_Mix / Motor_SetSigned 算术原样搬过来验证。
   不连硬件，纯数学校验方向与比例。"""

FULL = 1000
DEADZONE = 18
CENTER = 0x80
SPAN = CENTER - DEADZONE - 1          # = 109，与 main.c 的 AXIS_SPAN 一致
S_DIR = [+1, -1, +1, -1]   # FL, FR, RL, RR  与 Motor.c 的 s_dir 一致


def app_axis(raw, sign):
    d = (raw - CENTER) * sign
    if d > DEADZONE:
        d -= DEADZONE
    elif d < -DEADZONE:
        d += DEADZONE
    else:
        d = 0
    v = (d * FULL) // SPAN
    return max(-FULL, min(FULL, v))    # C 语言整除向零截断，d 可负


def chassis_mix(vx, vy, wz):
    w = [vx - vy - wz,
         vx + vy + wz,
         vx + vy - wz,
         vx - vy + wz]
    m = max(abs(x) for x in w)
    if m > FULL:
        w = [(x * FULL) // m for x in w]
    return w


def set_signed(w):
    """Motor_SetSigned 干的事：轮空间 pwm -> 乘极性 -> 限幅 -> (正转端, 反转端)"""
    out = []
    for v, d in zip(w, S_DIR):
        v = max(-950, min(950, v * d))
        out.append((v, 0) if v >= 0 else (0, -v))
    return out


def bridge(w):
    """真正写进 H 桥的有符号占空比（正 = 正转端导通）"""
    return [a - b for (a, b) in set_signed(w)]


def sign(x):
    return (x > 0) - (x < 0)


ok = True
def check(name, cond, extra=""):
    global ok
    print(("  PASS  " if cond else "  FAIL  ") + name + ("   " + extra if extra else ""))
    if not cond:
        ok = False


print("== 1. App_Axis 中位 / 端点 / 线性 ==")
check("raw=0x80 -> 0 (任意 sign)", app_axis(128, +1) == 0 and app_axis(128, -1) == 0)
check("sign=-1: 上推(raw=0) -> +1000", app_axis(0, -1) == 1000, str(app_axis(0, -1)))
check("sign=-1: 下拉(raw=255) -> -1000", app_axis(255, -1) == -1000, str(app_axis(255, -1)))
check("sign=+1: 右推(raw=255) -> +1000", app_axis(255, +1) == 1000)
check("sign=+1: 左推(raw=0) -> -1000", app_axis(0, +1) == -1000)
check("盲区: raw=128±18 -> 0",
      all(app_axis(128 + k, +1) == 0 for k in range(-18, 19)))

# 单调 + 线性：正向行程每格增量恒定（整数除法会有 1 的量化抖动）
vals = [app_axis(r, +1) for r in range(128 + DEADZONE, 256)]
steps = [vals[i + 1] - vals[i] for i in range(len(vals) - 1)]
check("线性: 每格增量 ≤1 的量化抖动", max(steps) - min(steps) <= 1,
      "step ∈ [%d,%d]" % (min(steps), max(steps)))
check("单调递增", all(vals[i] <= vals[i + 1] for i in range(len(vals) - 1)))
check("推到底正好满量程 +1000", vals[-1] == 1000)
neg = [app_axis(r, +1) for r in range(0, 128 - DEADZONE + 1)]
check("反推到 0 正好 -1000", neg[0] == -1000, str(neg[0]))
# 推一半约等于一半速度
half = app_axis(128 + DEADZONE + (127 - DEADZONE) // 2, +1)
check("推一半约 500/1000", 480 <= half <= 520, "half=%d" % half)

print("== 2. 摇杆 -> 三轴 方向 ==")
def sticks(lx=128, ly=128, rx=128):
    vx = app_axis(ly, -1)
    vy = app_axis(lx, +1)
    wz = app_axis(rx, -1)
    return vx, vy, wz

vx, vy, wz = sticks(ly=0)
check("左摇杆上推 -> vx>0 (前进)", vx > 0 and vy == 0 and wz == 0, "vx=%d" % vx)
vx, vy, wz = sticks(ly=255)
check("左摇杆下拉 -> vx<0 (后退)", vx < 0, "vx=%d" % vx)
vx, vy, wz = sticks(lx=255)
check("左摇杆右推 -> vy>0 (右横移)", vy > 0 and vx == 0, "vy=%d" % vy)
vx, vy, wz = sticks(lx=0)
check("左摇杆左推 -> vy<0 (左横移)", vy < 0, "vy=%d" % vy)
vx, vy, wz = sticks(rx=0)
check("右摇杆左推 -> wz>0 (左转/逆时针)", wz > 0, "wz=%d" % wz)
vx, vy, wz = sticks(rx=255)
check("右摇杆右推 -> wz<0 (右转/顺时针)", wz < 0, "wz=%d" % wz)

print("== 3. 麦轮解算 ==")
check("纯前进: 四轮同号同幅",
      chassis_mix(1000, 0, 0) == [1000, 1000, 1000, 1000])
check("纯右移: FL/RR 反向, FR/RL 正向",
      chassis_mix(0, 1000, 0) == [-1000, 1000, 1000, -1000],
      str(chassis_mix(0, 1000, 0)))
check("纯左转(CCW): 左侧反转, 右侧正转",
      chassis_mix(0, 0, 1000) == [-1000, 1000, -1000, 1000],
      str(chassis_mix(0, 0, 1000)))
check("三轴全满: 压缩到 ±1000",
      max(abs(x) for x in chassis_mix(1000, 1000, 1000)) == 1000,
      str(chassis_mix(1000, 1000, 1000)))
check("斜向(前进+右移): 幅度不变形 (FL/RR 0, FR/RL 满)",
      chassis_mix(1000, 1000, 0) == [0, 1000, 1000, 0],
      str(chassis_mix(1000, 1000, 0)))

print("== 4. 极性表作用与硬限幅 ==")
check("极性表: 左侧两轮同极性, 右侧两轮同极性, 左右相反",
      S_DIR[0] == S_DIR[2] and S_DIR[1] == S_DIR[3] and S_DIR[0] == -S_DIR[1],
      str(S_DIR))

# Motor.h 约定 pwm>0 = 车轮向前滚；s_dir 把轮空间换算到 H 桥空间。
# 右轮的桥侧值取反，正是因为右侧电机是镜像安装的。
b = bridge(chassis_mix(1000, 0, 0))
check("前进: 左轮桥侧正转 / 右轮桥侧反转（镜像安装，这才是车往前走）",
      b == [950, -950, 950, -950], str(b))
b = bridge(chassis_mix(-1000, 0, 0))
check("后退: 与前进完全反号", b == [-950, 950, -950, 950], str(b))
b = bridge(chassis_mix(0, 0, 1000))
check("左转: 左侧反转 / 右侧正转（镜像后仍同号组内一致）",
      b == [-950, -950, -950, -950], str(b))
check("零输入: 四路全 0", set_signed(chassis_mix(0, 0, 0)) == [(0, 0)] * 4)
check("硬限幅: 任何情况都不会同一路两端同时导通",
      all(not (v[0] > 0 and v[1] > 0)
          for v in set_signed([3000, -3000, 950, -950, 0, 4999])))
check("硬限幅 95%: 单端最大只有 950",
      all(max(v) <= 950 for v in set_signed([3000, -3000, -3000, 3000])))
check("int16 边界不溢出",
      all(-950 <= v <= 950 for v in bridge([-32768, 32767, 0, 1])))

print()
print("ALL PASS" if ok else "SOME CHECKS FAILED")
