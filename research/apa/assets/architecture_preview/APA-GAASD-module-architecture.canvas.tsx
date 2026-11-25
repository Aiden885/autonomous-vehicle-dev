import { CollapsibleSection, H1, H2, Text, useCanvasState, useHostTheme } from "cursor/canvas";

type Branch = { name: string; label: string; purpose: string; source?: string; children?: Branch[] };

const branches: Branch[] = [
  { name: "ApaDecision", label: "任务与恢复决策", purpose: "任务与恢复决策", source: "ApaModule.cc / apa_recovery_context.* / ApaRecoveryDecision",
    children: [
      { name: "ManageTaskLifecycle", label: "管理任务周期", purpose: "识别新任务、初始化、故障锁存" },
      { name: "CheckPlanningReady", label: "检查规划准备", purpose: "匹配停稳与当前帧起点风险，不替代异步快照检查", children: [
        { name: "ConfirmStandstill", label: "核对停稳确认", purpose: "匹配恢复编号、持续时间及当前速度" },
        { name: "CheckLiveStartSafety", label: "检查当前起点", purpose: "当前场景车身接触与净距风险，供恢复决策使用" },
      ] },
      { name: "AssessRecoveryContext", label: "评估恢复条件", purpose: "风险分类、场景变化、跨次恢复进展" },
      { name: "SelectRecoveryAction", label: "选择恢复动作", purpose: "保持、观察、等待、规划、查询或终止" },
      { name: "ManagePlanningJob", label: "管理异步规划任务", purpose: "GAASD 内异步提交、完成和取消；不是外部 worker" },
      { name: "AdmitPlanningResult", label: "接纳规划结果", purpose: "核对身份与实际起点，当前场景复核后更新路径版本" },
    ] },
  { name: "ApaPlanning", label: "异步路径规划", purpose: "异步路径规划", source: "apa_planning_job.cpp / apaParkingPathPlanning.c / apa_parking_search.cpp",
    children: [
      { name: "PreparePlanningScene", label: "准备规划场景", purpose: "任务内冻结场景与求解起点检查", children: [
        { name: "InitializeScene", label: "初始化快照场景", purpose: "按提交快照建立任务独占的查询上下文" },
        { name: "CheckSnapshotStart", label: "检查快照起点", purpose: "拒绝实体接触；净距不足按恢复许可分流，连接起点再复核" },
      ] },
      { name: "ResolvePlanningRequest", label: "解析规划请求", purpose: "车位几何、入口、坐标约定与目标约束" },
      { name: "GenerateCandidates", label: "生成泊车候选", purpose: "生成并在求解中检查候选", children: [
        { name: "GenerateGeometry", label: "生成几何候选", purpose: "保留四个源码分支，生成阶段完成离散化", children: [
          { name: "VerticalTailIn", label: "垂直尾入", purpose: "VT：垂直尾入" },
          { name: "ParallelParking", label: "平行泊入", purpose: "HT：平行泊入" },
          { name: "DiagonalParking", label: "斜列泊入", purpose: "类型3 / DTH_ED_VT：沿用斜列显示名，几何适用范围待核对" },
          { name: "VerticalHeadIn", label: "垂直头入", purpose: "类型4 / VH：垂直头入，不能删除或替换" },
          { name: "DiscretizeParkingPath", label: "离散泊车路径", purpose: "各几何分支按需调用；输出点列后再检查，不重复采样" },
        ] },
        { name: "SearchParkingRoute", label: "搜索泊车路线", purpose: "搜索根、车辆运动扩展、RS 连接、路径恢复" },
        { name: "ParkingExit", label: "泊出规划", purpose: "从实际库内位姿向库外目标求解" },
      ] },
      { name: "EvaluateCandidates", label: "筛选泊车候选", purpose: "不是全部候选生成后才开始的单向流水线", children: [
        { name: "CheckPathStructure", label: "检查路径结构", purpose: "容量、方向及坐标与里程一致性" },
        { name: "CheckCandidateSweep", label: "检查候选扫掠", purpose: "完整车身运动扫掠与目标约束" },
        { name: "CompareCandidateQuality", label: "比较候选质量", purpose: "换向、短段、几何和近障等代价" },
        { name: "PreviewCandidate", label: "预演候选执行", purpose: "独立实例中的控制、执行器和名义车辆预演" },
        { name: "RefineCandidate", label: "优化候选路径", purpose: "改善后重新检查，不直接删除短段" },
      ] },
      { name: "ClearanceRecoveryPlan", label: "净距恢复规划", purpose: "许可、有界前缀、连接及完整路线复核" },
      { name: "BuildPlanResult", label: "组织规划结果", purpose: "候选、请求身份和准确的失败原因" },
    ] },
  { name: "ApaControl", label: "安全运动执行", purpose: "安全运动执行", source: "apa_tracking_execution.cpp / apaMoco*V2.c / apaMocoActuator.c",
    children: [
      { name: "EstimateMotion", label: "估计实际运动", purpose: "有效新反馈帧先估计纵横向速度及横摆，供跟踪与安全复用" },
      { name: "ManageRecoveryPrefix", label: "管理恢复前缀", purpose: "跟踪前检查限制，进度更新后退出恢复前缀", children: [
        { name: "CheckPrefixLimits", label: "检查前缀限制", purpose: "前缀限速0.15 m/s、最长15 s；实际超限判定保留源码容差" },
        { name: "RestoreNormalClearance", label: "恢复正常安全裕量", purpose: "路径进度超过恢复前缀长度后，恢复正常安全裕量" },
      ] },
      { name: "SafeTrackingStep", label: "受约束跟踪单步", purpose: "同一跟踪事务内试算、约束、正式更新；状态接口仍需落实", children: [
        { name: "PreviewTrackingResponse", label: "试算跟踪响应", purpose: "试算名义响应，不推进真实状态，不从父级传递子 State" },
        { name: "ConstrainMotionRange", label: "约束运动距离", purpose: "按试算与当前场景计算本周期可行距离" },
        { name: "CommitTrackingStep", label: "正式更新跟踪", purpose: "从试算前真实条件正式计算一次，不再次积分试算状态", children: [
          { name: "ManageManeuverExecution", label: "管理机动执行", purpose: "方向段、挡位、转向准备、停车及结束" },
          { name: "ProjectPathProgress", label: "投影路径进度", purpose: "当前方向段与历史窗口内的连续投影" },
          { name: "PrepareTrackingReference", label: "准备跟踪参考", purpose: "参考位置、航向、曲率和响应预看" },
          { name: "BuildSpeedEnvelope", label: "构造速度包络", purpose: "曲率、短段、段末、恢复限速及本周期可用距离" },
          { name: "ComputeLongitudinalRequest", label: "计算纵向请求", purpose: "速度 PI、加速度与 jerk 约束" },
          { name: "ComputeLateralRequest", label: "计算横向请求", purpose: "曲率前馈、横偏/航向反馈及受限积分" },
        ] },
      ] },
      { name: "CheckMotionSafety", label: "检查在线安全", purpose: "当帧实际运动、响应制动预测和扫掠" },
      { name: "ArbitrateMotionCommand", label: "仲裁运动请求", purpose: "本帧安全、故障、恢复和仅规划覆盖" },
      { name: "ActuateVehicle", label: "执行踏板与挡位", purpose: "按物理反馈步推进，不按 holding 一律冻结；Bridge 不叠加 PID", children: [
        { name: "CheckActuationTiming", label: "判定执行器时间步", purpose: "有效新物理帧可推进，同帧重复事件仅作安全覆盖，不重复积分" },
        { name: "CheckActuationReadiness", label: "检查执行条件", purpose: "输入、允许、挡位、停车与超速检查" },
        { name: "ComputePedalCommand", label: "计算踏板命令", purpose: "目标与反馈、坡度及偏置补偿生成受限踏板" },
        { name: "ManageGearHold", label: "协调换挡驻停", purpose: "停稳换挡、停车保持与起步交接" },
      ] },
      { name: "BuildControlDiagnostic", label: "组织控制诊断", purpose: "跟踪进度、误差、状态及输出诊断" },
    ] },
];

function TreeBranch({ branch, depth = 0 }: { branch: Branch; depth?: number }) {
  const theme = useHostTheme();
  if (!branch.children) return <div style={{ padding: "8px 0", borderBottom: `1px solid ${theme.stroke.tertiary}` }}>
    <div style={{ fontSize: 13, fontWeight: 600, overflowWrap: "anywhere" }}>{branch.label} · {branch.name}</div>
    <div style={{ color: theme.text.secondary, fontSize: 13, lineHeight: 1.6 }}>{branch.purpose}</div>
  </div>;
  return <CollapsibleSection title={`${branch.label} · ${branch.name}`} defaultOpen={depth < 1} count={branch.children.length}>
    <p style={{ color: theme.text.secondary, fontSize: 13 }}>{branch.purpose}</p>
    {branch.source && <div style={{ color: theme.text.tertiary, fontSize: 12, marginBottom: 10, overflowWrap: "anywhere" }}>源码依据：{branch.source}</div>}
    {branch.children.map(child => <div key={child.name}><TreeBranch branch={child} depth={depth + 1} /></div>)}
  </CollapsibleSection>;
}

export default function ApaArchitecture() {
  const theme = useHostTheme();
  const [tab, setTab] = useCanvasState("apa-architecture-tab", "structure");
  const steps = [
    "接收输入，核对身份、时序和新任务，优先处理保护反馈与输入故障。",
    "按当前场景检查起点风险，更新任务与恢复决策；异步结果按身份、实际起点与当前场景复核。",
    "新反馈帧先估计实际运动；核对恢复前缀限制，到达控制步时按试算 → 可用距离 → 正式更新推进一次。",
    "按本帧预测检查在线安全，结合进度恢复正常裕量；必要时当帧停车、恢复或故障。",
    "完成安全覆盖 → 按有效物理反馈步推进执行器 → 发布匹配帧输出；同帧不重复积分，新物理微步不误冻结。",
  ];
  return <main style={{ color: theme.text.primary, background: theme.bg.editor, padding: 24, maxWidth: 1320, margin: "0 auto", fontSize: 14, lineHeight: 1.65 }}>
    <Text size="small" tone="secondary">2026-11-17 · 基于 apa_1112.zip 与 carla_bridge_1112.zip</Text>
    <H1>APA 的 GAASD 层级架构</H1>
    <p style={{ color: theme.text.secondary }}>这是供审核的设计预览，不是已创建的 GAASD 画布。算法全部在 GAASD 内执行，默认具备异步能力；Bridge 的职责与协议不变。</p>
    <nav style={{ display: "flex", gap: 8, margin: "18px 0 24px" }}>
      {[["structure", "查看模块层级"], ["semantics", "查看时序与边界"]].map(([key, title]) => <button key={key} onClick={() => setTab(key)} style={{ cursor: "pointer", padding: "8px 14px", borderRadius: 5, border: `1px solid ${theme.stroke.primary}`, background: tab === key ? theme.accent.control : theme.fill.tertiary, color: tab === key ? theme.text.onAccent : theme.text.primary }}>{title}</button>)}
    </nav>
    {tab === "structure" ? <>
      <H2>Main 顶层</H2>
      <p>ValidateInput → 任务决策与异步结果处理 → 已接纳路径的周期控制 → PublishOutput。此箭头表示信息衔接，不表示同步等待规划求解。</p>
      <p>ValidateInput 内分 ValidateFeedback 与 ValidateTaskRequest；动态场景版本、容量和障碍多边形仍随反馈校验，不归入仅新任务执行的检查。</p>
      <p>节点标题为“中文名 · 英文名”；默认模块别名与中文名一致。</p>
      <div style={{ display: "grid", gridTemplateColumns: "repeat(auto-fit, minmax(270px, 1fr))", gap: 24, alignItems: "start" }}>
        {branches.map(branch => <section key={branch.name} style={{ borderTop: `2px solid ${theme.stroke.primary}`, paddingTop: 12, minWidth: 0 }}><TreeBranch branch={branch} /></section>)}
      </div>
      <section style={{ marginTop: 28 }}><H2>安全按检查位置分布，底层算法共用</H2><p>任务准入、搜索扩展、候选检查、接收复核、在线控制各自调用相应安全能力。共用坐标、包络、碰撞、扫掠和制动预测定义；不同任务和预演不共享可写状态。</p></section>
      <section><H2>当前预置库不能只按名称复用</H2><p>两份本机库均有 483 条组件记录，含 144 条 Test 项，自动泊车分类为 13 条。已发现 AStar、CollisionCheck 等同名条目使用标量演示模板；APA 包装虽有真实 C 调用，也仍需核对版本、场景上下文和状态行为。基础运算优先复用，复杂算法按实际实现分类评估。</p></section>
    </> : <>
      <H2>单帧处理与异步边界</H2>
      <ol style={{ paddingLeft: 22 }}>{steps.map(step => <li key={step} style={{ padding: "8px 0" }}>{step}</li>)}</ol>
      <H2>三项不能省略的实现契约</H2>
      <p><strong>异步任务：</strong>请求身份、快照、取消、完成及过期结果拒收必须明确；没有假定某个官方任务组件已经存在。</p>
      <p><strong>状态隔离：</strong>在线控制、候选预演和搜索任务各自持有状态；父级不能提取或注入子 State。试算与正式更新属于同一跟踪事务，接口仍需落实。跟踪按控制步、执行器按物理步各推进一次；holding 不代表物理时间停止，同帧新安全事件可以覆盖停车但不重复积分。</p>
      <p><strong>场景与容量：</strong>100 点路径、64 条边界与 4096 个凸片不是同一数据层；不截断环境来迁就接口，不把请求级资源 ID 当作跨线程有效的地址。</p>
      <H2>Bridge 保持不动</H2><p>地图与车位、占用判断、目标构造、CARLA 数据读取、命令与身份核验、转向适配和独立保护仍由当前 Bridge 承担。GAASD 保留原对外协议和 C 踏板所有权。</p>
    </>}
    <footer style={{ marginTop: 28, paddingTop: 12, borderTop: `1px solid ${theme.stroke.primary}`, color: theme.text.tertiary, fontSize: 12 }}>
      详细设计：/data/aiden/文档/Pro/APA/APA_GAASD模块架构设计_20261117.md。当前未生成组件、改动画布或验证 CARLA 物理闭环。
    </footer>
  </main>;
}
