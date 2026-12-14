// Interface language: English (the source strings stay where they are) and
// Chinese (this dictionary). t(key, english, params) picks by the current
// language; {name} placeholders are filled from params. Static HTML carries
// data-i18n / data-i18n-title attributes: the English original is captured on
// first apply and restored when switching back. Exported data stays English.

const ZH = {
  // page chrome
  'doc.title': '打造你的机器人',
  'h1': '打造你的机器人',
  'robot': '机器人',
  'home.title': 'CanonMimic 项目主页',
  'presets.long': '从配方开始',
  'presets.short': '配方',
  'recipe.original': '原版机器人',
  'recipe.original.title': '出厂原样的机器人',
  'recipe.wide': '宽胯',
  'recipe.wide.title': '胯部最宽，手臂长，腿较短',
  'recipe.long': '长腿',
  'recipe.long.title': '腿接近最长，偏瘦',
  'recipe.stocky': '敦实',
  'recipe.stocky.title': '腿和手臂短，胯、肩、脚宽，大腿粗',
  'recipe.hulk': '壮汉',
  'recipe.hulk.title': '肩最宽，躯干长，四肢全部最粗。开启“粗=重”后，加粗的肢体也会变重',
  'recipe.random': '随机',
  'recipe.random.title': '按训练机体的抽取方式随机生成一个机体：30 个数值一起抽取，带有机体规律（质量随腿长、扭矩随体重）以及在 15 台训练机器人上测得的相关性。其质量就是抽到的值；开启“粗=重”后，只有之后再加粗的肢体才会变重',
  'howto': '玩法指南',
  'guide.title': '本页 8 步导览',
  'about.long': '这里的真实性',
  'about.short': '关于',
  'about.title': '这里的真实性',
  'skin.title': '切换本页的两种外观',
  'lang.title': '切换到英文',
  'basepop.eyebrow': '策略网络训练过的 15 台机器人',
  'side.key': '滑轨上的刻度标记原版机器人。滑轨两端是训练机体的取值范围。',
  'resetPart': '重置此部位',
  'notice.reset': '恢复原版机器人并播放录制',
  'kind': '类别',
  'motion': '动作',
  'export.eyebrow': '导出动作',
  'export.oneJson': '所选动作 · JSON',
  'export.oneCsv': '所选动作 · CSV',
  'export.allJson': '全部动作 · JSON',
  'export.allCsv': '全部动作 · CSV',
  'top.label': '顶部',
  'top.title': '回到顶部',
  'tour.skip': '跳过',
  'tour.back': '上一步',

  // buttons whose text the page also sets at runtime
  'btn.live': '启动实时仿真',
  'btn.track': '播放录制',
  'btn.pause': '暂停',
  'btn.play': '播放',
  'btn.mass.show': '显示质量',
  'btn.mass.hide': '隐藏质量',
  'btn.mon.show': '监视器',
  'btn.mon.hide': '隐藏监视器',
  'btn.export': '导出',
  'btn.smooth': '平滑：{v}',
  'btn.avoid': '手臂避让：{v}',
  'btn.heavy': '粗=重：{v}',
  'btn.heavy.off': '关',
  'btn.heavy.on': '开',
  'btn.heavy.same': '开，电机不变',
  'btn.skin': '外观：{v}',
  'skin.studio': '工作室',
  'skin.arcade': '街机',
  'on': '开',
  'off': '关',
  'heavy.title': '开（默认）：肢体加粗到原机器人的 w 倍时，质量最多变为 w 的平方倍；躯干和脚保持原质量，髋膝扭矩上限随体重上升（与机体生成器一致）。关：肢体只是画得更粗、碰撞体更粗，质量不变（机体生成器采用的规则）。开、电机不变：同样变重，但扭矩上限保持原值，于是机体相对力量更重。所有数值都限制在训练机体的取值范围内：越界会被卡在边界，然后躯干和脚、或扭矩上限也会随之微调。随机机体保持抽到的质量：只有之后加粗的肢体才会变重。点击循环：开、关、开（电机不变）。',
  'avoid.title': '修改过的机体会在本标签页重新适配参考动作。开：手臂与腿、胯、躯干保持 3 cm 间距（比原机器人长的手臂否则会被要求穿过它们）。关：不留此间距。',
  'smooth.title': '在两个仿真步之间插值绘制姿态（仿真每秒 50 步，屏幕每秒刷新 60 或 120 次）。关：逐步原样绘制。',
  'monitor.title': '实时仿真时：把参考动作显示为半透明蓝色机器人，并绘制跟踪误差随时间的曲线。',

  // boot / loading
  'boot.title': '正在加载仿真器',
  'boot.ready': '就绪',
  'boot.sub': '物理与策略网络都在你自己的设备上运行，没有任何计算在服务器上。',
  'boot.sim': '物理引擎：MuJoCo、WebAssembly',
  'boot.rt': '神经网络运行时',
  'boot.pol': '策略网络：一个网络驱动所有机器人',
  'boot.compile': '正在启动引擎与策略网络',
  'boot.robot': '机器人及其参考动作',
  'chip.loading': '正在加载实时仿真',
  'chip.go': '立即开始',
  'chip.loadingPct': '正在加载实时仿真 · {p} %',
  'chip.loadingRobot': '正在加载实时仿真机器人',
  'chip.startsWhenLoaded': ' · 加载完即开始',
  'chip.ready': '实时仿真已就绪',
  'chip.startsIn': ' · {n} 秒后开始',
  'chip.startsAtEnd': ' · 本动作结束后开始，还有 {n} 秒',
  'badge.text': '浏览器内实时仿真',
  'badge.title': '物理和策略网络正在本浏览器标签页内计算，不涉及服务器',
  'badge.slow': ' · {r}× 实时速度',

  // body parts and hints
  'part.legs': '腿部',
  'part.torso': '胯与躯干',
  'part.arms': '手臂',
  'part.feet': '足部',
  'part.mass': '质量',
  'part.strength': '力量',
  'part.tuning': '电机调校',
  'hint.legs': '腿长还会联动躯干高度、手臂与脚长、总质量以及髋膝扭矩上限：机体生成器将它们绑定在一起。',
  'hint.torso': '双腿与双臂的安装间距，以及躯干的高度。',
  'hint.arms': '手会随前臂一起伸缩。',
  'hint.feet': '脚保持机器人原有的形状，按比例缩放。',
  'hint.mass': '份额滑杆在总质量不变的前提下，把质量在该部位、躯干和其他部位之间转移。圆球显示每个连杆的质量。',
  'hint.strength': '每组关节可输出的最大扭矩。总质量也会影响髋膝上限。',
  'hint.tuning': '所有关节的刚度、阻尼与转子惯量。',
  'part.eyebrow': '身体部位',
  'tick.title': '原版机器人',
  'cnt.changed': '改了 {n} 项',
  'cnt.sliders': '{n} 个滑杆',

  // motion kinds
  'cat.dance': '舞蹈',
  'cat.act': '情景表演',
  'cat.run': '走跑',
  'cat.warm': '热身',
  'cat.gest': '手势',
  'cat.jump': '跳跃',
  'cat.floor': '地面',
  'cat.ball': '球类',
  'cat.more': '更多',
  'tag.live': '仅实时',
  'tag.video': '来自视频',
  'dot.pass': '跟踪：通过',
  'dot.fail': '跟踪：未通过',

  // status pills, tiles, time
  'pill.original': '原版机器人',
  'pill.yoursLive': '你的机体：可实时仿真',
  'pill.noLive': '机体已修改：仅外形预览，此机器人未准备实时仿真',
  'pill.geomPreview': '比例已修改：此机器人仅支持外形预览',
  'pill.yours': '你的机体',
  'pill.rec': '录制仿真，50 Hz',
  'pill.tracking': '跟踪：{v}',
  'pass': '通过',
  'fail': '未通过',
  'pill.live': '实时：在本标签页仿真',
  'pill.liveSlow': '实时：在本标签页仿真，本机 {r}× 实时速度',
  'pill.starting': '启动中',
  'pill.previewLetGo': '外形预览：松开滑杆即仿真',
  'pill.previewOnly': '外形预览：未仿真',
  'tile.leg': '腿长',
  'tile.mass': '总质量',
  'tile.hipTorque': '髋扭矩上限',
  'tile.kneeTorque': '膝扭矩上限',
  'tiles.title': '髋扭矩上限 /（体重 × 腿长）：当前机体 {a}，原版机器人 {b}',
  'val.original': '原始',
  'unit.s': ' 秒',
  'unit.ofTorso': ' %（相对躯干）',
  'time.standing': '站立姿态',

  // notices and errors
  'notice.noRec': '此动作没有存储的录制。点击“启动实时仿真”在浏览器中仿真。',
  'notice.recOriginal': '录制只有原版机器人的。{rest}',
  'notice.pressLive': '点击“启动实时仿真”在浏览器中仿真这个机体。',
  'notice.geomPreview': '在此机器人上，修改比例只能外形预览。',
  'notice.bodyPreview': '在此机器人上，修改后的机体只能外形预览。',
  'notice.liveBodies': '浏览器实时仿真目前只准备了 {a}。{b} 可播放录制。',
  'notice.liveBodies.none': '（无）',
  'notice.massOnly': '在 {base} 上，实时仿真只响应质量与电机滑杆。重置几何滑杆后即可实时运行。',
  'notice.noRef': '此动作在 {base} 上没有准备实时仿真参考。',
  'notice.bodyBuild': '该机体无法在仿真器中构建：{err}',
  'err.module': '仿真器模块加载不完整。请强制刷新页面（Ctrl+Shift+R）后重新启动实时仿真。',
  'err.liveStart': '实时仿真无法启动：{err}',
  'err.liveStop': '实时仿真已停止：{err}',
  'err.3d': '此浏览器无法启动 3D 视图：{err}',
  'err.pageData': '无法加载页面数据：{err}',
  'err.robot': '无法加载机器人 {base}：{err}',
  'err.liveIndex': '实时仿真索引未加载',
  'toast.live': '正在你的浏览器中实时仿真',
  'livenote.robot': '正在加载机器人及其参考动作……',
  'livenote.retarget': '正在把动作从 {a} 重定向到 {b}……',

  // live HUD
  'hud.main': '关节偏离参考 {deg}°，骨盆高度误差 {cm} cm，每步 {ms} ms',
  'hud.failed': '，在 {t} s 时失败',
  'hud.overlap': '（起始时该机体连杆重叠 {mm} mm，仅此一点就可能导致动作失败）',
  'hud.carried': '，参考自 {from} 移植，用时 {s} s',
  'hud.ik': '，参考已重定向，用时 {s} s',
  'hud.ikFail': '，重定向失败（改用简单适配）',

  // split layout
  'split.live': '实时仿真',
  'split.track': '录制',
  'split.live.title': '策略网络此刻就在本标签页驱动机器人',
  'split.track.title': '原版机器人在我们仿真中生成的录制',
  'tab.body': '机体',
  'tab.motion': '动作',
  'sec.robot': '机器人',

  // range note and about dialog
  'rangeNote': '滑杆范围：每个滑杆覆盖 15 台训练机器人的均值加减该量的三倍标准差。训练机体的各量是一起变化的，因此单独移动一个滑杆得到的机体虽仍在范围内，却不是策略网络见过的组合。',
  'about.h2': '这里的真实性',
  'about.close': '关闭',
  'about.p1': '一个策略网络驱动选择器里全部 15 台人形机器人。每个滑杆都限定在策略网络训练过的机体范围内，所以你可以改变比例、质量与电机，再看它努力跟上动作。',
  'about.p2': '<b>实时还是录制。</b>实时仿真在本标签页以每秒 50 个控制步运行 MuJoCo 物理和 ONNX 策略网络，不经过任何服务器。录制回放播放的是提前在 GPU 上跑好的仿真姿态。片段即使机器人摔倒也会播完，动作列表就是依据这些结果筛选的。',
  'about.p3': '<b>动作旁的小点。</b>每个点表示策略网络在未改动的机器人上按 SuperMimic 通过标准的表现：骨盆高度与参考相差不超过 25 cm，身体倾角接近参考。圆点为通过，方点为未通过。',
  'about.p4': '<b>滑杆做了什么。</b>质量与电机的改动直接作用于仿真中的机体，策略网络继续运行。几何改动会按生成器的拉伸规则重建机体并重新开始片段。两种方式都会在这里根据新数值重算策略网络的机体描述表，每一项都是机器人自身数值乘以你的比例。足、手和关节布局保持原厂设计。',
  'about.p5': '<b>联动的滑杆。</b>有些量被机体生成器拟合的规律绑定，本页遵守这些规律：改腿长会同时改变躯干高度、上臂长度、脚长、总质量以及髋膝扭矩上限。',
  'about.p6': '<b>比例改变后的参考。</b>机体改变后，其参考动作在这里用逆运动学重新适配，脚部目标按腿长比例缩放。这是本地近似，不是训练机体得到的从人体动作出发的 GPU 重定向；修改过机体的通过与否是对照这个本地参考判定的。',
  'about.p7': '<b>监视器。</b>监视器把参考姿态叠加为半透明蓝色机器人，并在播放时绘制跟踪误差曲线。',
  'about.credits': '参考动作来自 BONES-SEED 数据集。<a href="https://bones.studio/" target="_blank" rel="noopener">动作数据由 Bones Studio 提供</a>。物理引擎为 <a href="https://mujoco.org/" target="_blank" rel="noopener">MuJoCo</a>。',

  // guided tour (8 steps)
  'tour8.0.t': '打造你的机器人',
  'tour8.0.p': '一个策略网络驱动本页所有机器人。改变机器人的身体，选一个动作，看同一个策略网络在浏览器实时仿真中跟踪它。',
  'tour8.1.t': '选一台机器人',
  'tour8.1.p': '从策略网络训练过的 15 台人形机器人中任选一台开始。',
  'tour8.2.t': '或从配方开始',
  'tour8.2.p': '宽胯、长腿、敦实、壮汉，或按训练机体的方式随机抽一个身体。',
  'tour8.3.t': '改变身体',
  'tour8.3.p': '选一个身体部位，拖动它的滑杆。每个滑杆都在训练机体覆盖的范围内。',
  'tour8.4.t': '选动作类别',
  'tour8.4.p': '舞蹈、情景表演、走跑、热身、手势、跳跃、地面动作或球类。',
  'tour8.5.t': '选一个动作',
  'tour8.5.p': '机器人立刻开始。小点表示原版机器人在我们的仿真中是否通过该动作：圆点通过，方点未通过。',
  'tour8.6.t': '看跟踪效果',
  'tour8.6.p': '监视器把参考动作画成半透明蓝色机器人，并绘制跟踪误差。',
  'tour8.7.t': '轮到你了',
  'tour8.7.p': '你在这里搭出的多数身体对策略网络都是新面孔。拖动 3D 视图四处看看。顶部的“玩法指南”可随时再看本导览。',
  // first-visit tour (3 steps)
  'tour3.0.t': '选一台机器人',
  'tour3.0.p': '一个策略网络驱动全部 15 台机器人。从任意一台开始。',
  'tour3.1.t': '改变它的身体',
  'tour3.1.p': '试试配方，或选一个身体部位拖动滑杆。',
  'tour3.2.t': '选一个动作',
  'tour3.2.p': '同一个策略网络在你搭出的身体上跟踪它，在你的浏览器里实时仿真。',
  'tour.next': '下一步',
  'tour.start': '开始体验',
  'tour.load.bg': '后台正在加载实时仿真 · {p} %',
  'tour.load.ready': '实时仿真已就绪：导览结束即开始',

  // export UI notes (the exported data itself stays English)
  'export.preparing': '正在准备导出……',
  'export.progress': '正在导出 {k}/{n} · {label}……',
  'export.nothing': '没有可导出的内容。',
  'export.done': '已下载 {name}',
  'export.failed': '导出失败：{err}',

  // slider labels
  'slider.log_leg': '腿长',
  'slider.log_share': '大腿占腿长比例',
  'slider.res_torso': '躯干高度',
  'slider.res_upper_arm': '上臂长度',
  'slider.log_forearm': '前臂与手长度',
  'slider.log_hip_w': '胯宽',
  'slider.log_shoulder_w': '肩宽',
  'slider.res_foot': '脚长',
  'slider.log_foot_w': '脚宽',
  'slider.log_ankle_h': '踝高',
  'slider.log_thick_thigh': '大腿粗细',
  'slider.log_thick_shank': '小腿粗细',
  'slider.log_thick_upper_arm': '上臂粗细',
  'slider.log_thick_forearm': '前臂粗细',
  'slider.res_mass': '总质量',
  'slider.log_share_thigh': '大腿质量（相对躯干）',
  'slider.log_share_shank': '小腿质量（相对躯干）',
  'slider.log_share_foot': '足部质量（相对躯干）',
  'slider.log_share_upper_arm': '上臂质量（相对躯干）',
  'slider.log_share_forearm_hand': '前臂与手质量（相对躯干）',
  'slider.res_torque_hip': '髋扭矩上限',
  'slider.res_torque_knee': '膝扭矩上限',
  'slider.log_torque_ankle': '踝扭矩上限',
  'slider.log_torque_waist': '腰扭矩上限',
  'slider.log_torque_shoulder': '肩扭矩上限',
  'slider.log_torque_elbow': '肘扭矩上限',
  'slider.log_torque_wrist': '腕扭矩上限',
  'slider.family_kp': '位置增益（kp），全部关节',
  'slider.family_zeta': '阻尼比，全部关节',
  'slider.family_armature': '转子惯量，全部关节',

  // motion labels
  'motion.m01': '跳跃转体一周',
  'motion.m02': '跳跃转体四分之三周',
  'motion.m03': '跳跃',
  'motion.m04': '嘻哈两步转体',
  'motion.m05': '嘻哈弹动',
  'motion.m06': '嘻哈手臂律动',
  'motion.m07': '派对舞（胯部）',
  'motion.m08': '爬行',
  'motion.m09': '跪地',
  'motion.m10': '投球',
  'motion.m11': '跛行踢腿',
  'motion.m12': '嘻哈滑步',
  'motion.n01': '冲刺起步转半周',
  'motion.n02': '转体一周后跑开',
  'motion.n03': '弧线慢跑',
  'motion.n04': '转身慢跑起步',
  'motion.n05': '高抬腿慢跑后停下',
  'motion.n06': '嘻哈螃蟹步',
  'motion.n07': '嘻哈奔跑步',
  'motion.n08': '挥臂胜利舞',
  'motion.n09': '迪斯科：手指与胯',
  'motion.n10': '四方向萨尔萨步',
  'motion.n11': '跳跃伸手',
  'motion.n12': '跳绳',
  'motion.n13': '向前跳',
  'motion.n14': '向前爬',
  'motion.n15': '跪姿起身',
  'motion.v01': '篮球运球',
  'motion.v02': '运球后起舞',
  'motion.p01': '萨尔萨转半周',
  'motion.p02': '双手举顶舞',
  'motion.p03': 'Vogue 舞造型',
  'motion.p04': '舞蹈组合',
  'motion.p05': '流行天后舞步',
  'motion.p06': '手臂字母舞',
  'motion.p07': '马卡雷纳',
  'motion.p08': '机械舞',
  'motion.p09': '民族舞步',
  'motion.p10': '深蹲',
  'motion.p11': '甩套索并拉回',
  'motion.p12': '假装骑马',
  'motion.p13': '挥斧劈柴',
  'motion.p14': '人群中欢呼',
  'motion.p15': '倒退慢跑',
  'motion.w01': '体侧屈拉伸',
  'motion.w02': '体前屈',
  'motion.w03': '触脚尖拉伸',
  'motion.w04': '转体扭腰',
  'motion.w05': '手腕热身',
  'motion.w06': '扩胸热身',
  'motion.w07': '原地高抬腿',
  'motion.w08': '起跑前凝神',
  'motion.g01': '敬礼',
  'motion.g02': '鞠躬',
  'motion.g03': '扶帽致意',
  'motion.g04': '主厨飞吻',
  'motion.g05': '热烈鼓掌',
  'motion.g06': '指人嘲笑',
  'motion.g07': '抓蚊子',
  'motion.g08': '拍拍肩膀'
};

function detect() {
  const q = location.search.match(/[?&]lang=(zh|en)(?:&|$)/);
  if (q) return q[1];
  try { const s = localStorage.getItem('byor_lang'); if (s === 'zh' || s === 'en') return s; } catch (e) {}
  return /^zh\b/i.test(navigator.language || '') ? 'zh' : 'en';
}

let lang = detect();
const listeners = [];

export function getLang() { return lang; }

export function t(key, en, params) {
  let s = lang === 'zh' && ZH[key] !== undefined ? ZH[key] : en;
  if (params) for (const k of Object.keys(params)) s = s.split('{' + k + '}').join(String(params[k]));
  return s;
}

// Static HTML: capture the English original once, then swap by language.
export function applyStatic() {
  document.documentElement.lang = lang === 'zh' ? 'zh-CN' : 'en';
  document.title = t('doc.title', 'Build Your Own Robot');
  for (const el of document.querySelectorAll('[data-i18n]')) {
    if (el.__i18nEn === undefined) el.__i18nEn = el.innerHTML;
    const k = el.getAttribute('data-i18n');
    const next = lang === 'zh' && ZH[k] !== undefined ? ZH[k] : el.__i18nEn;
    if (el.innerHTML !== next) el.innerHTML = next;
  }
  for (const el of document.querySelectorAll('[data-i18n-title]')) {
    if (el.__i18nTitleEn === undefined) el.__i18nTitleEn = el.title;
    const k = el.getAttribute('data-i18n-title');
    const next = lang === 'zh' && ZH[k] !== undefined ? ZH[k] : el.__i18nTitleEn;
    if (el.title !== next) el.title = next;
  }
}

export function setLang(l) {
  if (l !== 'zh' && l !== 'en') return;
  if (l === lang) { applyStatic(); return; }
  lang = l;
  try { localStorage.setItem('byor_lang', l); } catch (e) {}
  applyStatic();
  for (const f of listeners) { try { f(l); } catch (e) { /* one listener must not break the rest */ } }
}

export function onLang(f) { listeners.push(f); }

// Data-driven labels: the id keys into the dictionary, the config label is
// the English fallback.
export const motionLabel = (m) => t('motion.' + m.id, m.label);
export const motionTag = (m) => m.tag === 'from a video' ? t('tag.video', m.tag) : t('tag.live', m.tag || 'live only');
export const sliderLabel = (s) => t('slider.' + s.id, s.label);
export const catLabel = (id, en) => t('cat.' + id, en);
export const partLabel = (p) => t('part.' + p.id, p.label);
export const partHint = (p) => t('hint.' + p.id, p.hint);
