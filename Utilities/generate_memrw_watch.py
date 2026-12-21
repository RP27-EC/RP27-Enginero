"""从指定固件离线提取地址、真实类型与大小，生成本工程MemRW3观察/调参配置；不连接硬件。"""
from pathlib import Path
import argparse
import json
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--elf', type=Path, required=True, help='本次烧录所用AXF/ELF，必须显式指定')
parser.add_argument('--gdb', type=Path, help='arm-none-eabi-gdb.exe路径')
parser.add_argument('--output', type=Path, default=ROOT / '27_Enginero_Gimbal_观察_MemRW3.json')
args = parser.parse_args()
elf = args.elf.resolve()
if not elf.is_file():
    raise SystemExit(f'固件不存在：{elf}')
gdb = str(args.gdb or shutil.which('arm-none-eabi-gdb') or
          r'C:\ST\STM32CubeCLT_1.21.0\GNU-tools-for-STM32\bin\arm-none-eabi-gdb.exe')
items = []
curves = {}


def add(group, name, label, curve=False):
    """登记一个需要观察的标量。group指定中文分组，name为命名空间内字段路径，label为含义及单位；curve为true时同时登记曲线。不在此处猜测地址或类型。"""
    name = 'my_engineer::' + name
    items.append((group, name, label))
    if curve:
        curves[name] = label


def fields(group, root, entries):
    """批量登记同一对象下的标量字段。将root与entries中的相对字段名拼接后交给add，统一保留该组中文说明；只更新生成清单。"""
    for field, label in entries:
        add(group, root + '.' + field, label)


fields('发射系统', 'systemShoot.info', [
    ('commandValid', '0x00命令在有效期内0/1'), ('refereeValid', '0x02裁判包在有效期内0/1'),
    ('enable', '有效开轮总使能0/1'), ('feedMode', '拨盘模式：停止0/单发1'),
    ('fireAllowed', '裁判包有效、主板剩余热量严格大于config门槛且允许发数为正0/1'), ('ready', '0xFD准备完成0/1'),
    ('online[0]', '左摩擦轮首帧已到且未超时0/1'), ('online[1]', '右摩擦轮首帧已到且未超时0/1'),
    ('online[2]', '拨盘首帧已到且未超时0/1'), ('newSpeedSamples', '有效弹速变化事件累计次数'),
    ('duplicateSpeedPackets', '与上一有效弹速相同的旧包累计次数'), ('invalidSpeedPackets', '无效弹速包累计次数'),
    ('taskCycles', '发射1ms任务累计周期'), ('lastUpdateMs', '发射任务最近完成时刻ms'),
    ('txErrors', 'CAN汇总电流帧提交失败累计次数'),
    ('lastTxStatus', '最近CAN提交状态：复位0/成功1/错误2/忙3等'),
    ('shot.sequence', '本地弹速变化序号U16，自然回绕'), ('shot.sample_ms', '最近新弹速接收时刻ms，旧值不续期')])
add('摩擦轮曲线', 'systemShoot.info.wheelRpm[0]', '左摩擦轮归一化转速rpm', True)
add('摩擦轮曲线', 'systemShoot.info.wheelRpm[1]', '右摩擦轮归一化转速rpm', True)
add('摩擦轮曲线', 'shootFriction.speed.target_speed_rpm', '双轮当前目标转速幅值rpm', True)
fields('摩擦轮状态', 'shootFriction', [
    ('frictionState', '摩擦轮：停0/起转1/正常2/脉冲3/恢复4/故障5'),
    ('stopReason', '停因：无0/失能1/失联3/离线4/轮堵6/参数9等'), ('ready', '双轮速度稳定且就绪0/1'),
    ('frictionAttempts', '本次开轮摩擦轮解堵已尝试次数'), ('clearShotHistoryRequest', '写1清弹速统计和差速峰值，自动回0，不改变已学转速')])
for field, label in [('currentLeft', '左摩擦轮输出电流原始码'), ('currentRight', '右摩擦轮输出电流原始码'),
                     ('wheelSpeedDifferenceRpm', '归一化左减右即时轮速差rpm'),
                     ('shotIntervalPeakDifferenceRpm', '相邻新测速间轮速差最大幅值rpm，保留正负号')]:
    add('摩擦轮曲线', 'shootFriction.' + field, label, True)
add('摩擦轮状态', 'shootFriction.shotIntervalDifferenceValid', '已形成完整测速间隔差速峰值0/1')
for field, label in [('actual_m_s', '最近新测速弹速m/s'), ('target_m_s', '自适应目标弹速m/s'),
                     ('statistics.variance_m2_s2', '最近100新样本弹速总体方差(m/s)²')]:
    add('弹速统计', 'shootFriction.speed.' + field, label, True)
fields('弹速统计', 'shootFriction.speed', [
    ('statistics.count', '统计窗口有效样本数0~100'), ('statistics.mean_m_s', '窗口平均弹速m/s'),
    ('statistics.range_m_s', '窗口最大减最小弹速m/s'), ('statistics.observed_min_m_s', '窗口实际最小弹速m/s'),
    ('statistics.observed_max_m_s', '窗口实际最大弹速m/s'), ('statistics.min_m_s', '当前统计过滤下限m/s'),
    ('statistics.max_m_s', '当前统计过滤上限m/s'), ('learning', '自适应当前允许学习0/1'),
    ('adjusted_count', '弹速自适应调速累计次数'), ('feedback_valid', '新测速对自适应仍新鲜0/1'),
    ('config_valid', '自适应参数有效0/1')])
fields('拨盘状态', 'shootDial', [
    ('dialState', '拨盘：未校准0/找基准1/回退2/就绪3/单发4/暂停5/卸力6/校准失败7/参数错8/反转9/等轮速10/重试11'),
    ('stopReason', '停因：无0/失能1/失联3/离线4/拨盘堵7/参数9/裁判10'),
    ('calibrated', '机械基准校准完成0/1'), ('calibrationOutput', '当前校准独立输出许可0/1'),
    ('holdOutput', '当前采用位置保持0/1；堵转卸力时必须为0'),
    ('calibrationRequest', '写1请求寻找基准并按输出轴角回退，自动回0；须有新鲜0x00和拨盘反馈'),
    ('acceptedShots', '已接受单发命令累计次数'), ('completedShots', '拨盘单发到位累计次数，不代表真实出弹数'),
    ('rejectedShots', '条件不足或忙时丢弃的发射请求周期数'), ('jamCount', '正常拨盘堵转卸力累计次数'),
])
for field, label in [('dialAngleDeg', '拨盘输出轴实际角度°'), ('targetAngleDeg', '拨盘输出轴目标角度°'),
                     ('errorAngleDeg', '拨盘输出轴目标减实际误差°'),
                     ('dialSpeedTargetRpm', '拨盘直接双环PID转子速度目标rpm'), ('measuredSpeedRpm', '拨盘实际转子速度rpm'),
                     ('currentDial', '拨盘最终电流指令原始码')]:
    add('拨盘曲线', 'shootDial.' + field, label, True)
fields('单发延迟统计', 'shootDial', [
    ('lastShotDelayMs', '单发命令到新弹速值接收的最近延迟ms，包含通信延迟'),
    ('shotDelaySamples', '已匹配新弹速的单发累计数'), ('shotDelayTimeouts', '等待弹速超时或队列溢出的累计数'),
    ('shotDelayValid', '已有有效延迟样本0/1'), ('shotDelayWaiting', '尚有等待测速的请求0/1'),
    ('singleDelayStatistics.count', '最近100个延迟窗口的样本数'), ('singleDelayStatistics.meanMs', '窗口延迟均值ms'),
    ('singleDelayStatistics.varianceMs2', '窗口延迟总体方差ms²'), ('singleDelayStatistics.minMs', '窗口最短延迟ms'),
    ('singleDelayStatistics.maxMs', '窗口最长延迟ms'), ('singleDelayStatistics.rangeMs', '窗口延迟极差ms'),
    ('clearDelayStatisticsRequest', '写1清延迟统计，自动回0，不取消机械动作')])

fields('主板热量许可', 'systemShoot.info', [('remainingHeat','主板报告剩余热量原值'), ('coolingRate','主板冷却速率原值，仅观察，不本地补算'), ('allowedShootCount','主板允许发弹数'), ('heatAllowed','新鲜主板剩余热量严格大于config门槛0/1')])
add('主板热量许可','shootConfig.heat.minimumRemainingHeat','接纳单发剩余热量门槛，严格大于；默认100，不本地预扣或估算')

# 新状态与错误历史均为本板RAM观察量，不写入协议保留位。
fields('装头与自动校准','systemShoot.info',[
    ('masterOnline','主板全链路在线0/1'),('headPresent','双轮持续在线确认装头0/1'),
    ('headConfirming','装头在线确认计时中0/1'),('calibrationAttempted','本装头/使能周期已尝试校准0/1')])
add('装头与自动校准','shootConfig.headOnlineConfirmMs','双摩擦轮持续在线确认装头ms')
fields('拨盘解堵与恢复','shootDial',[
    ('retryUsed','本发已使用唯一自动重试0/1'),('awaitingNewTrigger','卸力异常解除后等待新沿，仍零电流0/1'),
    ('recoveryElapsedMs','当前反转/异常卸力经过ms'),('retrySuccessCount','自动重试成功历史次数'),
    ('retryFailureCount','自动重试失败历史次数'),('holdJamCount','保持堵转历史次数'),('calibrationFailureCount','校准失败/中断历史次数')])
diag=(ROOT/'Applications/05_System/Include/Core/sys_diagnostics.hpp').read_text(encoding='utf-8')
error_body=diag.split('enum class ESystemError : uint8_t {',1)[1].split('COUNT',1)[0]
for index,(_,label) in enumerate(re.findall(r'^\s*(\w+),\s*///<\s*(.+)$',error_body,re.M)):
    add('本板错误历史','systemDiagnostics.count['+str(index)+']',label)
add('本板错误历史','systemDiagnostics.clearRequest','写1清全部历史次数；不清当前故障和动作，自动回0')
# 配置字段直接读取源码的丰富注释，保持JSON与唯一配置入口含义一致。
header = (ROOT / 'Applications/01_Configuration/Include/Shoot/conf_shoot.hpp').read_text(encoding='utf-8')
for typ, member, group in [('SFrictionParam', 'friction', '摩擦轮调参'), ('SDialParam', 'dial', '拨盘输出轴角度及控制调参')]:
    body = header.split('struct ' + typ + ' {', 1)[1].split('\n};', 1)[0]
    for line in body.splitlines():
        m = re.match(r'\s*(\w+)\s+(\w+)\s*(?:=|\{).*?;\s*///<\s*(.*)', line)
        if not m:
            continue
        kind, field, label = m.groups()
        if kind == 'SPidParam':
            for sub, caption in [('kp', 'Kp比例'), ('ki', 'Ki积分'), ('kd', 'Kd微分'),
                                 ('integralLimit', '误差积分限幅'), ('outputLimit', '控制输出限幅')]:
                add(group + ' PID', f'shootConfig.{member}.{field}.{sub}', field + ' ' + caption + '；' + label)
        else:
            add(group, f'shootConfig.{member}.{field}', label)
add('发射超时调参', 'shootConfig.motorTimeoutMs', '单台CAN反馈超时ms，未收到首帧始终离线')
for field, label in [
    ('enabled', '弹速自适应开关0/1，默认0；关闭仍统计'), ('step_up_rpm', '每新测速升速步长rpm'),
    ('step_down_rpm', '每新测速降速步长rpm'), ('max_speed_rpm', '自适应目标上限rpm'),
    ('margin_m_s', '限速预留余量m/s'), ('deadband_m_s', '目标弹速死区m/s'),
    ('fallback_limit_m_s', '配置弹速上限m/s，当前串口无该字段'), ('feedback_timeout_ms', '新测速实时调速超时ms'),
    ('settle_time_ms', '允许学习前稳定等待ms'), ('max_sample_age_ms', '测速统计最长样本年龄ms'),
    ('statistics_min_m_s', '有效弹速下限m/s，零和负值始终排除'), ('statistics_max_m_s', '有效弹速上限m/s')]:
    add('弹速自适应调参', 'shootConfig.adaptive.' + field, label)

fields('钩爪状态', 'gripperModule.publishedInfo_', [
    ('state', '钩爪：禁用0/等反馈1/归位2/等待3/寻找4/拉升5/故障6'),
    ('fault', '钩爪故障：无0/命令超时1/反馈超时2/电机错3/使能超时4/CAN失败5'),
    ('txErrors', '钩爪CAN提交失败累计次数')])
for i, side in enumerate(['左', '右']):
    for field, label in [('online', '反馈在线0/1'), ('hooked', '本轮挂住锁存0/1'), ('angleDeg', '实际电机角度°'),
                         ('targetDeg', '平滑目标电机角度°'), ('speedRadS', '实际速度rad/s'),
                         ('torqueNm', '实际扭矩N·m'), ('motorStatus', 'DM原始运行/故障码')]:
        add('钩爪状态', f'gripperModule.publishedInfo_.{field}[{i}]', side + '钩爪' + label,
            field in ['angleDeg', 'targetDeg'])
gripper = (ROOT / 'Applications/01_Configuration/Include/Chassis/conf_gripper.hpp').read_text(encoding='utf-8')
for field, label in re.findall(r'\bp\.(\w+(?:\[\d+\])?)\s*=.*?;\s*///<\s*([^\n]+)', gripper):
    add('钩爪编译期配置（只读）', 'gripperConfig.' + field, label + '；const配置，修改源码重编译生效')

fields('USART10接收命令', 'systemBoardLink.commands_', [
    ('launcher.launcher_enable', '主板开轮使能0/1'), ('launcher.trigger_cmd', '主板触发电平0/1，上升沿单发'),
    ('launcher.feed_mode', '主板拨盘模式停止0/单发1'), ('triggerEdges', '有效触发上升沿累计数'),
    ('referee.remaining_heat', '主板剩余热量原值'), ('referee.cooling_rate', '主板冷却速率原值'),
    ('referee.allowed_shoot_count', '主板允许发数原值'), ('referee.bullet_speed', '主板当前弹速原值m/s'),
    ('link', '板间链路：初始0/离线1/在线2')])
for i in range(4):
    add('USART10接收命令', f'systemBoardLink.commands_.valid[{i}]', f'0x0{i}包有效0/1')
    add('USART10接收命令', f'systemBoardLink.commands_.timestamp[{i}]', f'0x0{i}包真实DMA到达时刻tick，当前1tick=1ms')
for field, label in [('rxFrames', '系统接受帧数'), ('rxIgnored', '系统拒绝帧数'), ('txErrors', '反馈DMA提交错误数'),
                     ('refereeEventsDropped', '裁判事件队列满时丢弃最旧事件数')]:
    add('通信统计', 'systemBoardLink.statistics_.' + field, label)
for field, label in [('rxDroppedBytes', '串口缓存溢出丢字节累计'), ('rxInvalidHeaders', '结构错误帧头累计'),
                     ('uartRestarts', '串口错误恢复尝试累计'), ('staleChunks','过期DMA块丢弃次数'), ('txErrors', '空闲时DMA提交失败累计')]:
    add('通信统计', 'boardCommunication.statistics_.' + field, label)
for i, packet in enumerate(['FC云台', 'FD发射', 'FB钩爪', 'FE通用']):
    for field, label in [('txDue', '逻辑应发送请求数'), ('txSubmitted', '成功提交数'), ('txBusyDropped', '遇忙跳过的旧采样数')]:
        add('通信发送分频统计', f'systemBoardLink.statistics_.{field}[{i}]', packet + label)
fields('0xFD实际反馈快照', 'systemBoardLink.feedback_.launcher', [
    ('launcher_state', '发射反馈状态：锁定0/开启1/异常2，3保留'), ('ready_to_fire', '准备完成0/1'),
    ('fric1_heartbeat', '左摩擦轮在线0/1'), ('fric2_heartbeat', '右摩擦轮在线0/1'),
    ('feed_heartbeat', '拨盘在线0/1'), ('fault_code', '故障：正常0/堵转或内部故障1/离线或发送异常2')])
for root, label in [('fricMotor_L', '左摩擦轮'), ('fricMotor_R', '右摩擦轮'), ('dialMotor', '拨盘'),
                    ('gripperMotor_L', '左钩爪'), ('gripperMotor_R', '右钩爪'),
                    ('gimbalMotor_Visualyaw', '图传Yaw'), ('gimbalMotor_Visualpitch', '图传Pitch'),
                    ('gimbalMotor_Shootlyaw', '发射Yaw'), ('gimbalMotor_Shootlpitch', '发射Pitch')]:
    add('已注册电机设备', root + '.motorStatus', label + '驱动状态：复位-1/离线0/停1/转2/堵3/错4')
    add('已注册电机设备', root + '.deviceStatus', label + '设备注册状态：初始0/正常1/错误2等')


# 双云台及UART7观察：设备实测、估算和控制目标使用不同标签。
fields('ATOM UART7', 'systemGimbal.info', [
    ('commandValid','0x01云台控制包有效0/1'),('imuFresh','IMU最新不同源时间戳仍新鲜0/1'),
    ('imuReady','IMU连续有效确认且启动静止结束0/1'),('imuAgeMs','IMU最近新采样本地年龄ms'),
    ('sourceGeneration','IMU源时钟重启次数'),('cycles','双云台1ms累计周期'),('txErrors','云台CAN提交失败累计'),
    ('modeEdges','0x01逐包检测模式边沿累计'),('enableEdges','0x01逐包检测使能边沿累计'),
    ('lastPitchTx','2006 CAN提交结果：初始0/成功1/错误2/忙3等'),
    ('canFault[0]','发射云台CAN输出故障锁存0/1，总使能新上升沿清除'),('canFault[1]','图传CAN输出故障锁存0/1，总使能新上升沿清除')])
for i, label in enumerate(('发射Yaw','发射Pitch','图传Yaw')):
    add('DM使能确认',f'systemGimbal.info.dmReady[{i}]',label+'已收到本轮使能后的新反馈确认0/1')
    add('DM使能确认',f'systemGimbal.info.enableExpired[{i}]',label+'本轮使能确认超时0/1')
fields('ATOM UART7', 'atomImu.feedback_', [
    ('valid','已收到CRC与数值有效的新采样0/1'),('sourceUs','40位源采样时刻us'),('syncUs','40位同步时刻us'),
    ('receivedMs','最近新采样本地接收时刻ms'),('sequence','不同源时间戳采样累计序号'),('generation','源时钟重启计数')])
for f,label in [('frames','结构与数值有效帧累计'),('crcErrors','CRC8错误累计'),('invalidValues','无效浮点/四元数累计'),('duplicates','重复源时间戳累计'),('droppedBytes','缓存不足丢字节累计'),('uartRestarts','UART7恢复尝试累计')]:
    add('ATOM接收统计','atomImu.statistics.'+f,label)
for i in range(4):add('ATOM原始数据',f'atomImu.feedback_.quaternion[{i}]',f'原始单位四元数 {"wxyz"[i]}')
for i,axis in enumerate('XYZ'):
    add('ATOM原始数据',f'atomImu.feedback_.gyroRadS[{i}]',axis+'轴原始角速度rad/s')
fields('双云台状态','gimbalModule.info',[
    ('home','2006归位：未归位0/正向寻找1/回退2/就绪3/故障4'),('homed','2006位置基准有效0/1'),
    ('visualSource','图传目标来源：主板机械目标0/IMU实际方向跟随1'),
    ('shootActive','发射云台实际运行许可0/1'),('visualActive','图传云台实际运行许可0/1'),
    ('shootGyroMode','发射实际生效模式：机械0/陀螺仪1'),('imuReady','机构收到IMU有效许可0/1'),
    ('shootReason','发射停因：无0/失能1/命令2/离线3/驱动4/IMU5/归位6/参数7/静止等待8/CAN9/姿态不可解10'),
    ('visualReason','图传停因：无0/失能1/命令2/离线3/驱动4/IMU5/归位6/参数7/静止等待8/CAN9/姿态不可解10'),
    ('syncFault','IMU跟随误差持续超过阈值0/1；观察标志不联锁另一组'),
    ('pitchZeroCounts','2006输出轴0°对应的转子累计计数，顶限位减73728'),
    ('transitions','使能/模式/几何变化发生重新接管的周期数'),('sourceTransitions','图传目标来源切换累计'),
    ('homeStarts','2006开始归位累计'),('homeFailures','2006归位故障累计')])
add('双云台操作','gimbalModule.homeRequest','写1请求2006重新归位，须有效总使能；处理后回0')
for i,label in enumerate(('发射Yaw','发射Pitch','图传Yaw','图传Pitch')):
    add('四轴状态',f'gimbalModule.info.online[{i}]',label+'真实CAN反馈在线0/1')
    add('四轴状态',f'gimbalModule.info.targetClamped[{i}]',label+'目标/向外速度被机械限位约束0/1')
    for field,caption in [('angleDeg','实测机械输出轴角度°'),('speedDegS','实测机械输出轴速度°/s'),('targetDeg','控制目标角度°'),('plannedDeg','平滑内部目标角度°'),('plannedSpeedDegS','平滑内部目标速度°/s'),('output','电机轴扭矩N·m' if i<3 else '电流原始码')]:
        add('云台曲线',f'gimbalModule.info.{field}[{i}]',label+caption,field in ('angleDeg','targetDeg','output'))
    for field,caption in [('direction','反馈/输出方向±1'),('gearRatio','减速比：直驱1，RM2006为36'),('zeroMotorDeg','DM反馈轴机械零位°，2006使用归位零点'),('minDeg','机械输出轴下限°'),('maxDeg','机械输出轴上限°'),('maxSpeedDegS','输出轴速度限幅°/s'),('maxAccelerationDegSS','输出轴目标加速度限幅°/s²'),('outputLimit','扭矩限幅N·m' if i<3 else '电流原始码限幅'),('outputSlewPerS','输出变化率，失能直接0')]:
        add('云台四轴调参',f'gimbalConfig.axis[{i}].{field}',label+caption)
    for loop in ('positionPid','speedPid'):
        for field,caption in [('kp','Kp'),('ki','Ki'),('kd','Kd'),('integralLimit','误差积分限幅'),('outputLimit','环输出限幅')]:
            add('云台PID调参',f'gimbalConfig.axis[{i}].{loop}.{field}',label+' '+loop+' '+caption)
for i,label in enumerate(('Yaw','Pitch')):
    add('IMU与图传同步',f'gimbalModule.info.imuAngleDeg[{i}]','发射IMU修正后'+label+'姿态°',True)
    add('IMU与图传同步',f'gimbalModule.info.imuRateDegS[{i}]','发射IMU光轴'+label+'变化率°/s')
    add('IMU与图传同步',f'gimbalModule.info.visualEstimatedDeg[{i}]','图传'+label+'估算姿态°，非独立IMU实测',True)
    add('IMU与图传同步',f'gimbalModule.info.syncErrorDeg[{i}]','发射减图传估算'+label+'方向误差°',True)
for i,axis in enumerate(('X','Y','Z')):
    add('云台安装与零位',f'gimbalConfig.imuAxisMap[{i}]',f'IMU安装基准{axis}取原始轴：±1=X/±2=Y/±3=Z，须为右手系')
for field,caption in [('imuMountDeg','IMU相对发射机构安装'),('imuZeroDeg','用户姿态零位'),('visualBaseDeg','图传相对公共基座安装')]:
    for i,axis in enumerate(('Yaw','Pitch','Roll')):add('云台安装与零位',f'gimbalConfig.{field}[{i}]',caption+axis+'°')
gimbal_header=(ROOT/'Applications/01_Configuration/Include/Gimbal/conf_gimbal.hpp').read_text(encoding='utf-8')
body=gimbal_header.split('    float imuMountDeg',1)[1]
for line in body.splitlines():
    m=re.match(r'\s*(?:float|uint32_t)\s+(\w+)\s*=.*?;\s*///<\s*(.*)',line)
    if m:add('云台归位与时效调参','gimbalConfig.'+m[1],m[2])
fields('0xFC实际反馈','systemBoardLink.feedback_.gimbal',[
    ('yaw_online','发射Yaw在线0/1'),('pitch_online','发射Pitch在线0/1'),('gimbal_motor_online','图传两电机均在线0/1'),
    ('gimbal_enable_status','至少一套云台实际运行0/1'),('ctrl_mode_status','发射实际生效模式：机械0/陀螺仪1'),
    ('yaw_rad','发射实际Yaw rad，须结合在线/模式/使能判断有效'),('pitch_rad','发射实际Pitch rad，须结合在线/模式/使能判断有效')])


# libc++与libstdc++成员布局按本目标选择，并通过GDB实际解析验证，不复制另一版地址。
if elf.suffix.lower() == '.axf':
    items = [(g, n.replace('._M_elems[', '.__elems_['), l) for g, n, l in items]
commands = ['set pagination off', 'set print pretty off', 'set print elements 0',
            'printf "APP_ENUM_SIGNED|%u\\n", ((my_engineer::EAppStatus)-1) < (my_engineer::EAppStatus)0']
for i, (_, name, _) in enumerate(items):
    commands.extend([f'printf "BEGIN|{i}\\n"', f'ptype {name}',
                     f'printf "WATCH|{i}|%lu|%lu\\n", (unsigned long)&({name}), (unsigned long)sizeof({name})'])
with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=elf.parent,
                                 prefix='.memrw-', suffix='.gdb', delete=False) as f:
    f.write('\n'.join(commands) + '\n')
    command_file = Path(f.name)
try:
    result = subprocess.run([gdb, '-nx', '-batch', elf.name, '-x', command_file.name], cwd=elf.parent,
                            capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=60)
finally:
    command_file.unlink(missing_ok=True)
rows = {}
for index, description, addr, size in re.findall(r'BEGIN\|(\d+)\s+type = (.*?)\s+WATCH\|\d+\|(\d+)\|(\d+)', result.stdout, re.S):
    rows[int(index)] = (int(addr), int(size), description.strip())
if result.returncode or len(rows) != len(items):
    raise SystemExit('固件符号/类型提取失败，不生成猜测地址：\n' + result.stdout + result.stderr)
app_signed = 'APP_ENUM_SIGNED|1' in result.stdout


def extend_type(description, size):
    """把GDB ptype描述和sizeof映射为MemRW3标量类型。明确区分浮点、bool和枚举的底层有符号性；类型或大小不能确认时抛出异常，禁止生成猜测配置。"""
    t = re.sub(r'\b(?:const|volatile)\b', '', description).strip()
    if t.startswith('enum '):
        base = re.search(r'(?<!:): (unsigned char|signed char|unsigned int|int|unsigned short|short)\s*\{', t)
        if base:
            t = base[1]
        elif 'my_engineer::EAppStatus ' in t:
            t = 'int' if app_signed else 'unsigned int'
        else:
            raise ValueError('未确认枚举底层有符号性：' + t)
    if t == 'bool':
        assert size == 1
        return 'U8'
    if t in ('float', 'double'):
        assert size == (4 if t == 'float' else 8)
        return 'Float' if t == 'float' else 'Double'
    if re.fullmatch(r'(?:unsigned |signed )?(?:char|short(?: int)?|int|long(?: int)?|long long(?: int)?)', t):
        return ('U' if t.startswith('unsigned') else 'I') + str(size * 8)
    raise ValueError('非受支持标量，禁止猜测类型：' + t)


old = json.loads(args.output.read_text(encoding='utf-8')) if args.output.exists() else {}
old_plugins = {p['plugin_id']: p for p in old.get('plugins', [])}
old_chart = old_plugins.get('chart', {}).get('payload', {})
old_curves = {c['variable_name']: c for c in old_chart.get('legends', [])}
old_nodes = {}


def collect(nodes):
    """递归收集已有观察表的标量节点。以source_name建立旧节点索引，便于重新生成时保留用户的中文标签、开关和刷新率；不读取目标板内存。"""
    for node in nodes:
        if node.get('variable'):
            old_nodes[node['source_name']] = node
        collect(node.get('children', []))


collect(old_plugins.get('table', {}).get('payload', {}).get('roots', []))
variables, groups, legends = [], {}, []
palette = [(220, 45, 70, 255), (40, 125, 235, 255), (35, 150, 105, 255),
           (148, 65, 195, 255), (235, 125, 20, 255), (0, 180, 180, 255)]
for i, (group, name, label) in enumerate(items):
    address, size, actual_type = rows[i]
    kind = extend_type(actual_type, size)
    if not (0x24000000 <= address < 0x24050000 or 0x08000000 <= address < 0x08100000):
        raise SystemExit(f'地址不在本目标AXI RAM或Flash：{name} {address:#x}')
    variables.append(dict(name=name, address=address, ext_type=kind, size=size))
    prior = old_nodes.get(name, {})
    variable = dict(variable_name=name, variable_address=address, variable_type=kind, variable_size=size,
                    enabled=prior.get('variable', {}).get('enabled', True),
                    refresh_hz=prior.get('variable', {}).get('refresh_hz', 2))
    selected_label = prior.get('label', label)
    if name == 'my_engineer::systemShoot.info.fireAllowed' and selected_label == '裁判包有效且剩余热量、允许发数均正0/1':
        selected_label = label
    if ('（仅注册）' in selected_label and name.startswith('my_engineer::gimbalMotor_')) or '参考' in selected_label or name == 'my_engineer::shootConfig.friction.maxAttempts' or re.fullmatch(r'my_engineer::gimbalConfig\.axis\[[0-3]\]\.gearRatio', name):
        selected_label = label
    groups.setdefault(group, []).append(dict(label=selected_label, source_name=name,
        source_address=address, expanded=prior.get('expanded', True), variable=variable, children=[]))
    if name in curves:
        curve = dict(old_curves.get(name, {}))
        curve.update(variable_name=name, variable_address=address, variable_type=kind, variable_size=size)
        curve.setdefault('curve_name', curves[name]); curve.setdefault('color', list(palette[len(legends) % len(palette)]))
        curve.setdefault('visible', True); curve.setdefault('display_scale', 1.0)
        legends.append(curve)
roots = [dict(label=group, source_name='', source_address=0, expanded=True, variable=None, children=children)
         for group, children in groups.items()]
chart_payload = dict(old_chart, legends=legends)
chart_payload.setdefault('show_sparse_points', False); chart_payload.setdefault('sparse_point_threshold', 200)
table_payload = dict(old_plugins.get('table', {}).get('payload', {}), roots=roots)
table_payload.setdefault('show_svd', False); table_payload.setdefault('svd_path', None); table_payload.setdefault('svd_registers', [])
debug = old_plugins.get('debug', dict(plugin_id='debug', payload=dict(breakpoints=[], source_root_override=str(ROOT), start_mode='Attach')))
config = dict(elf_path=str(elf), probe_chip='STM32H723VGTx', probe_protocol='SWD',
              probe_speed_khz=old.get('probe_speed_khz', 5000), variables=variables,
              plugins=[dict(plugin_id='chart', payload=chart_payload), dict(plugin_id='table', payload=table_payload), debug] +
              [p for p in old.get('plugins', []) if p['plugin_id'] not in ('chart', 'table', 'debug')])
args.output.write_text(json.dumps(config, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(f'MemRW3: {len(items)} scalars verified by AXF/ELF ptype/address/sizeof, {len(legends)} curves, 2Hz default table')
print(args.output)
