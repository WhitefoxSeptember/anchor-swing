using Godot;
using System.Collections.Generic;

// 鞭子 / 绳子
//
// 场景里配置好了：
// - Handle：一小段刚体（柄），柄头（原点）作为固定支点
// - Ball0..N：绳子的小球（RigidBody2D）
// - PinJoint2D：把柄和小球、以及小球之间一节节钉起来
//
// 脚本只负责：
// - 让柄绕着固定的柄头旋转，朝向鼠标（用鼠标挥动鞭子）
// - 每帧把小球位置同步到 Line2D，画出绳子
// - 鼠标滚轮：在末端实例化 / 移除一节（复用 RopeSegment 场景）
public partial class Rope : Node2D
{
	// 用来延长时实例化的单节场景（在 Inspector 里指向 RopeSegment.tscn）
	[Export] public PackedScene SegmentScene { get; set; }
	[Export] public float SegmentLength { get; set; } = 16.0f;  // 物理单节长度：调大=物理节点更少、力更容易传导（显示靠下面细分保持顺滑）
	[Export] public int VisualSubdivisions { get; set; } = 4;   // 每个物理节之间在 Line2D 上再细分成几段（只影响显示，不加物理/碰撞）
	[Export] public float HandleLength { get; set; } = 40.0f;   // 柄长（用来换算绳子长度范围）
	[Export] public float MinLengthRatio { get; set; } = 0.5f;  // 绳子最短 = 柄长的几倍
	[Export] public float MaxLengthRatio { get; set; } = 3.0f;  // 绳子最长 = 柄长的几倍
	[Export] public float MaxTurnSpeed { get; set; } = 14.0f;   // 柄每秒最多转多少弧度（限速防止一帧甩过头把绳子拉长）
	[Export] public float SettleDamping { get; set; } = 0.4f;   // 无重力下，绳子/锚残余转动的衰减速度（越大越快静止；太大甩起来会发"肉"，0=关闭）
	[Export] public float SwingDrive { get; set; } = 6.0f;      // 甩绳子时的"带动力"：柄旋转时把整条绳子往同方向带的强度（越大越跟手、甩起来越有劲，0=关闭）
	[Export] public float SwingDriveMax { get; set; } = 0.85f;  // 单帧带动的上限（0~1）：把绳节速度往"随柄刚性旋转"的目标拉多少，1=完全跟手（偏硬），小一点更像鞭子甩尾

	[ExportGroup("重量 / 手感")]
	[Export] public float RootMass { get; set; } = 0.5f;          // 根部（靠柄）每节质量
	[Export] public float TailMass { get; set; } = 2.5f;          // 尾端（挂锚处）每节质量，根轻尾重
	[Export] public float BendingStiffness { get; set; } = 80.0f; // 抗弯刚度：越大越硬，像粗麻绳；越小越像软绳
	[Export] public float AnchorMass { get; set; } = 6.0f;        // 末端锚的质量：越重，甩起来越像拖着铁锚的铁链

	[ExportGroup("抗拉伸 / 弹性")]
	[Export] public float MaxStretchRatio { get; set; } = 1.05f;  // 每节最多能被拉到静止长度的几倍（越接近 1 越不易拉长）
	[Export] public int ConstraintIterations { get; set; } = 4;   // 每帧位置约束迭代次数：越多，重锚下越不容易被拉开
	[Export] public float JointBias { get; set; } = 0.7f;         // PinJoint2D 的纠正强度（0~0.9）：越大越"硬"，回弹越快

	[ExportGroup("锚 / 卡墙")]
	[Export] public float ReleasePullSpeed { get; set; } = 900.0f; // 卡住后，末端被"拉离锚"的速度超过此值就会被拽开（越大越难拽开）
	[Export] public float EjectSpeed { get; set; } = 700.0f;       // save：右键把卡住的锚垂直于墙面弹出的初速度
	[Export] public float RestickCooldown { get; set; } = 0.35f;   // 弹出后，多少秒内不会又被墙粘住（防止刚弹开就重新卡上）

	[ExportGroup("甩玩家")]
	[Export] public float SwingStiffness { get; set; } = 40.0f;   // 玩家朝鼠标方向的回正强度：越大越"跟手"，越小摆动越慵懒
	[Export] public float SwingDamping { get; set; } = 3.0f;      // 摆动阻尼：越大越快停下，越小越像自由钟摆一直荡

	private Line2D _line;
	private RigidBody2D _handle;
	private RigidBody2D _anchor;               // 末端的锚（比绳节重很多），始终钉在最后一节上
	private PinJoint2D _anchorJoint;           // 把锚钉到当前末端的铰链
	private Area2D _anchorHitbox;              // 锚上比锚本体小一圈的碰撞探测区，用来检测墙
	private bool _anchorStuck;                 // 锚是否已经卡在墙上
	private Vector2 _stuckPosition;            // 卡住瞬间锚的世界坐标，卡住期间死死钉在这里
	private Vector2 _wallNormal = new Vector2(0, -1);  // 卡住那面墙的外法线方向（save 弹出用）
	private Vector2 _approachVel;              // 撞墙瞬间锚的速度（用来求墙面法线）
	private Vector2 _handlePivot;              // 固定的柄头位置
	private int _minSegments;
	private int _maxSegments;
	private float _restickTimer;               // >0 期间锚不会被墙粘住（刚弹出后的冷却）
	private float _handleAngularVel;           // 柄这一帧的角速度（弧度/秒），用来把绳子往同方向带动
	private readonly List<RigidBody2D> _bodies = new();
	private readonly List<PinJoint2D> _joints = new();

	// —— 对外接口：给 Player 控制"甩玩家"模式、摄像机聚焦点、滚轮开关 ——
	public bool AnchorStuck => _anchorStuck;                                   // 锚是否卡在墙上
	public Vector2 AnchorFocusPoint => (_anchor != null && IsInstanceValid(_anchor)) ? _anchor.GlobalPosition : _handlePivot;  // 摄像机聚焦锚用
	public Vector2 PlayerPoint => _handlePivot;                               // 玩家（=支点）的世界坐标
	public bool WheelEnabled { get; set; } = true;                            // 是否允许滚轮增减节数

	private bool _playerSwingMode;
	private float _swingRadius = 1.0f;                                        // 甩玩家时，玩家绕锚旋转的半径（进入该模式时锁定）
	private float _swingAngle;                                                // 玩家相对锚的当前角度（钟摆状态）
	private float _swingVel;                                                  // 摆动角速度（提供惯性/动量）
	private bool _driving;                                                    // 这一帧玩家是否在主动甩（主动甩时不做静止阻尼，保证力能充分传导）
	// 甩玩家模式：为 true 时，改为让玩家（支点）绕着卡住的锚做钟摆运动，而不是甩锚
	public bool PlayerSwingMode
	{
		get => _playerSwingMode;
		set
		{
			// 刚进入该模式时，锁定当前"锚->玩家"的距离作为摆长，并用当前朝向初始化钟摆
			if (value && !_playerSwingMode && _anchor != null && IsInstanceValid(_anchor))
			{
				Vector2 fromAnchor = _handlePivot - _anchor.GlobalPosition;
				_swingRadius = Mathf.Max(1.0f, fromAnchor.Length());
				_swingAngle = fromAnchor.Angle();
				_swingVel = 0.0f;
			}
			_playerSwingMode = value;
		}
	}

	public override void _Ready()
	{
		_line = GetNode<Line2D>("Line2D");
		_handle = GetNode<RigidBody2D>("Handle");
		_anchor = GetNodeOrNull<RigidBody2D>("Anchor");
		_anchorJoint = GetNodeOrNull<PinJoint2D>("PinAnchor");
		_anchorHitbox = GetNodeOrNull<Area2D>("Anchor/AnchorHitbox");
		// 锚的小碰撞区碰到墙（StaticBody2D）时，让锚卡住
		if (_anchorHitbox != null)
			_anchorHitbox.BodyEntered += OnAnchorHitboxBodyEntered;
		// 柄头（柄的原点）就是固定支点，记住它的初始位置
		_handlePivot = _handle.GlobalPosition;

		// 绳子长度范围 = 柄长的 MinLengthRatio~MaxLengthRatio 倍，换算成节点数
		_minSegments = Mathf.Max(2, Mathf.RoundToInt(HandleLength * MinLengthRatio / SegmentLength));
		_maxSegments = Mathf.Max(_minSegments, Mathf.RoundToInt(HandleLength * MaxLengthRatio / SegmentLength));

		// 收集场景里配置好的小球和铰链（Handle、Anchor 及其铰链不算绳子小球）
		foreach (Node child in GetChildren())
		{
			if (child is PinJoint2D joint && joint != _anchorJoint)
				_joints.Add(joint);
			else if (child is RigidBody2D body && body != _handle && body != _anchor)
				_bodies.Add(body);
		}

		if (_anchor != null)
			_anchor.Mass = AnchorMass;

		// 让所有铰链更"硬"一点，配合下面的距离约束一起减少拉伸
		foreach (PinJoint2D joint in _joints)
			joint.Bias = JointBias;
		if (_anchorJoint != null)
			_anchorJoint.Bias = JointBias;

		ApplyMassGradient();
	}

	public override void _PhysicsProcess(double delta)
	{
		_driving = false;
		_handleAngularVel = 0.0f;
		_restickTimer = Mathf.Max(0.0f, _restickTimer - (float)delta);

		if (_playerSwingMode && _anchorStuck && _anchor != null && IsInstanceValid(_anchor))
		{
			SwingPlayerAroundAnchor(delta);   // 甩玩家：玩家绕卡住的锚旋转
		}
		else
		{
			SwingHandleTowardMouse(delta);    // 甩锚：柄绕固定支点旋转指向鼠标
			ApplySwingDrive(delta);           // 带动力：柄旋转时把整条绳子往同方向带
		}

		ApplyBending();
		HoldStuckAnchor();
		ApplyDistanceConstraint();
		ApplyRopeDamping(delta);
	}

	// 无重力时链条一旦有横向速度就会一直绕着支点转（角动量守恒、没有回正力）。
	// 这里每帧对残余速度做指数衰减，让不甩时能慢慢静止下来，而不是自己乱转。
	private void ApplyRopeDamping(double delta)
	{
		// 正在主动甩时不衰减，保证甩绳子的力能充分传导到锚；只在放手/静止时收住残余转动
		if (SettleDamping <= 0.0f || _driving)
			return;
		float k = Mathf.Exp(-SettleDamping * (float)delta);
		foreach (RigidBody2D b in _bodies)
		{
			b.LinearVelocity *= k;
			b.AngularVelocity *= k;
		}
		if (_anchor != null && IsInstanceValid(_anchor) && !_anchorStuck)
		{
			_anchor.LinearVelocity *= k;
			_anchor.AngularVelocity *= k;
		}
	}

	// 甩锚：柄头固定不动，柄绕着它旋转、指向鼠标。
	// 用限速的方式转向目标角度，避免鼠标猛甩时一帧转过巨大角度、
	// 给绳子注入过大速度导致 PinJoint2D 被瞬间拉长。
	private void SwingHandleTowardMouse(double delta)
	{
		_handle.GlobalPosition = _handlePivot;
		Vector2 toMouse = GetGlobalMousePosition() - _handlePivot;
		if (toMouse.Length() > 1.0f)
		{
			float target = toMouse.Angle();
			float diff = Mathf.AngleDifference(_handle.GlobalRotation, target);
			float maxStep = MaxTurnSpeed * (float)delta;
			float step = Mathf.Clamp(diff, -maxStep, maxStep);
			_handle.GlobalRotation = _handle.GlobalRotation + step;
			// 记下柄这一帧的角速度，供带动力把绳子往同方向甩
			_handleAngularVel = step / Mathf.Max(0.0001f, (float)delta);
			// 柄还没转到鼠标方向 = 正在主动甩，这一帧不做静止阻尼
			if (Mathf.Abs(diff) > 0.02f)
				_driving = true;
		}
	}

	// 带动力：甩绳子时，柄绕支点旋转会"带"着整条绳子往同方向转。
	// 对每个绳节（以及未卡住的锚），朝"随柄一起刚性旋转"的目标速度
	// (ω × r) 拉近一部分，越靠尾端半径越大、被甩得越快，形成有劲的鞭甩。
	// 只在主动甩（_driving）时生效，放手后交给阻尼自然收住。
	private void ApplySwingDrive(double delta)
	{
		if (SwingDrive <= 0.0f || !_driving || Mathf.Abs(_handleAngularVel) < 0.001f)
			return;
		float k = Mathf.Clamp(SwingDrive * (float)delta, 0.0f, SwingDriveMax);
		DriveTowardRotation(_bodies, k);
		if (_anchor != null && IsInstanceValid(_anchor) && !_anchorStuck)
		{
			Vector2 r = _anchor.GlobalPosition - _handlePivot;
			Vector2 targetVel = new Vector2(-r.Y, r.X) * _handleAngularVel;   // ω × r
			_anchor.LinearVelocity = _anchor.LinearVelocity.Lerp(targetVel, k);
		}
	}

	private void DriveTowardRotation(List<RigidBody2D> bodies, float k)
	{
		foreach (RigidBody2D b in bodies)
		{
			Vector2 r = b.GlobalPosition - _handlePivot;
			Vector2 targetVel = new Vector2(-r.Y, r.X) * _handleAngularVel;   // 绕支点刚性旋转时该点的速度
			b.LinearVelocity = b.LinearVelocity.Lerp(targetVel, k);
		}
	}

	// 甩玩家：锚卡在墙上不动，玩家（支点）像钟摆一样绕着锚摆动。
	// 和甩锚一致地"朝鼠标方向发力"——鼠标方向相当于钟摆的"重力方向"，
	// 玩家被朝鼠标角度回正、但带角速度惯性（会甩过头、松手后继续荡，再被阻尼收住）。
	private void SwingPlayerAroundAnchor(double delta)
	{
		_driving = true;   // 甩玩家全程算主动操控，交给下面的钟摆阻尼处理，不叠加静止阻尼
		float dt = (float)delta;
		Vector2 anchorPos = _anchor.GlobalPosition;
		Vector2 toMouse = GetGlobalMousePosition() - anchorPos;
		if (toMouse.Length() > 1.0f)
		{
			// 朝鼠标角度的回正力（弹簧）+ 阻尼，构成一个受驱动的阻尼钟摆
			float err = Mathf.AngleDifference(_swingAngle, toMouse.Angle());
			float accel = err * SwingStiffness - _swingVel * SwingDamping;
			_swingVel += accel * dt;
		}
		else
		{
			_swingVel -= _swingVel * SwingDamping * dt;
		}
		// 限速，避免猛甩时角速度过大把绳子拉长
		_swingVel = Mathf.Clamp(_swingVel, -MaxTurnSpeed, MaxTurnSpeed);
		_swingAngle += _swingVel * dt;

		_handlePivot = anchorPos + new Vector2(Mathf.Cos(_swingAngle), Mathf.Sin(_swingAngle)) * _swingRadius;
		_handle.GlobalPosition = _handlePivot;
		_handle.GlobalRotation = (anchorPos - _handlePivot).Angle();
	}

	public override void _Process(double delta)
	{
		UpdateLine();
	}

	// 抗弯刚度：把每三个相邻小球往“拉直”的方向推，模拟粗麻绳的硬度。
	// 相邻三点 a-b-c，若弯折，b 会偏离 a、c 的中点，施加恢复力把它推回。
	private void ApplyBending()
	{
		if (BendingStiffness <= 0.0f)
			return;
		for (int i = 1; i < _bodies.Count - 1; i++)
		{
			RigidBody2D a = _bodies[i - 1];
			RigidBody2D b = _bodies[i];
			RigidBody2D c = _bodies[i + 1];
			Vector2 mid = (a.GlobalPosition + c.GlobalPosition) * 0.5f;
			Vector2 force = (mid - b.GlobalPosition) * BendingStiffness;
			// 给 b 施力拉直，两侧邻居施加等量反作用力，保持整体动量守恒
			b.ApplyCentralForce(force);
			a.ApplyCentralForce(-force * 0.5f);
			c.ApplyCentralForce(-force * 0.5f);
		}
	}

	// 锚的碰撞探测区碰到墙时触发：把锚就地冻住，卡在墙上
	private void OnAnchorHitboxBodyEntered(Node2D body)
	{
		if (_anchorStuck || _anchor == null || !IsInstanceValid(_anchor))
			return;
		// 刚拽下来/弹出的冷却期内，不要立刻又被墙粘住
		if (_restickTimer > 0.0f)
			return;
		_anchorStuck = true;
		_stuckPosition = _anchor.GlobalPosition;   // 记住卡住的位置，之后每帧都钉回这里
		_approachVel = _anchor.LinearVelocity;     // 撞墙瞬间的速度，稍后求墙面法线用
		// 动量必须"当场"卸掉：设置速度在查询刷新期间是允许的（只有 Freeze/FreezeMode 不行）。
		// 若把清零也推迟，锚已被当成固定支点、链条却还带着挥动的切向速度，
		// 会绕着锚把线速度转成旋转，表现为整条绳子诡异地自旋。
		_anchor.LinearVelocity = Vector2.Zero;
		_anchor.AngularVelocity = 0.0f;
		foreach (RigidBody2D b in _bodies)
		{
			b.LinearVelocity = Vector2.Zero;
			b.AngularVelocity = 0.0f;
		}
		// 只有真正的冻结推迟到查询刷新之后，否则会命中
		// "Can't change this state while flushing queries" 报错。
		CallDeferred(nameof(StickAnchor));
	}

	// 让锚冻结为静态，之后整条链就以锚为支点摆动。
	// 必须通过 CallDeferred 调用，因为 Freeze/FreezeMode 不能在物理查询刷新期间修改。
	private void StickAnchor()
	{
		if (_anchor == null || !IsInstanceValid(_anchor))
			return;
		_wallNormal = ComputeWallNormal(_approachVel);   // 记住墙面外法线，save 时朝这个方向弹出
		_anchor.LinearVelocity = Vector2.Zero;
		_anchor.AngularVelocity = 0.0f;
		_anchor.FreezeMode = RigidBody2D.FreezeModeEnum.Static;
		_anchor.Freeze = true;
	}

	// 卡住期间，每帧把锚强行钉回卡住时的位置并清零速度，
	// 这样即使拉扯（力度还不足以拽开）也纹丝不动，绝不漂移。
	private void HoldStuckAnchor()
	{
		if (!_anchorStuck || _anchor == null || !IsInstanceValid(_anchor))
			return;
		_anchor.GlobalPosition = _stuckPosition;
		_anchor.LinearVelocity = Vector2.Zero;
		_anchor.AngularVelocity = 0.0f;
	}

	// 松开锚：重新变回可自由运动的刚体
	private void ReleaseAnchor()
	{
		if (!_anchorStuck || _anchor == null || !IsInstanceValid(_anchor))
			return;
		_anchorStuck = false;
		_anchor.Freeze = false;
	}

	// 求"卡住那面墙"的外法线：优先沿撞墙方向打一条射线取墙面法线，
	// 打不到就用撞墙速度的反方向，再不行就用"锚->末端小球"（末端在墙外侧）方向兜底。
	private Vector2 ComputeWallNormal(Vector2 approach)
	{
		if (approach.LengthSquared() > 1.0f)
		{
			Vector2 dir = approach.Normalized();
			PhysicsDirectSpaceState2D space = GetWorld2D().DirectSpaceState;
			var query = PhysicsRayQueryParameters2D.Create(
				_anchor.GlobalPosition, _anchor.GlobalPosition + dir * 48.0f);
			query.CollisionMask = 1;   // 墙层
			query.Exclude = new Godot.Collections.Array<Rid> { _anchor.GetRid() };
			Godot.Collections.Dictionary hit = space.IntersectRay(query);
			if (hit.Count > 0)
			{
				Vector2 n = (Vector2)hit["normal"];
				if (n.LengthSquared() > 0.0001f)
					return n.Normalized();
			}
			return -dir;
		}
		if (_bodies.Count > 0)
		{
			Vector2 toChain = _bodies[_bodies.Count - 1].GlobalPosition - _anchor.GlobalPosition;
			if (toChain.LengthSquared() > 0.0001f)
				return toChain.Normalized();
		}
		return new Vector2(0, -1);
	}

	// save：右键把卡住的锚垂直于墙面弹出。只有锚卡在墙上时才有效。
	private void EjectAnchor()
	{
		if (!_anchorStuck || _anchor == null || !IsInstanceValid(_anchor))
			return;
		_anchorStuck = false;
		_playerSwingMode = false;                     // 退出甩玩家（若在其中）
		_restickTimer = RestickCooldown;              // 弹出后短暂不粘，避免贴着墙又被叼回去
		_anchor.Freeze = false;
		_anchor.LinearVelocity = _wallNormal * EjectSpeed;
		_anchor.AngularVelocity = 0.0f;
	}

	// 柄头旋转后，柄的末端（PinHandle 所在、Ball0 挂着的点）的世界坐标
	private Vector2 HandleTip()
	{
		return _handlePivot + new Vector2(Mathf.Cos(_handle.GlobalRotation), Mathf.Sin(_handle.GlobalRotation)) * HandleLength;
	}

	// 距离约束：PinJoint2D 是"软"约束，重锚一拉就会被拉长。
	// 这里每帧再做几轮硬约束——一旦某一节被拉过了 MaxStretchRatio 倍静止长度，
	// 就按质量把两端拉回来，并抵消沿链条方向的"分离"速度，从而几乎去掉弹性回弹。
	private void ApplyDistanceConstraint()
	{
		if (_bodies.Count == 0)
			return;

		// 卡住时：若末端被往"离开锚"的方向拽得够快（大力拽），就把锚拽开、恢复正常。
		// 甩玩家模式下锚要当作稳定支点，不允许被拽开。
		if (_anchorStuck && !_playerSwingMode && _anchor != null && IsInstanceValid(_anchor))
		{
			RigidBody2D last = _bodies[_bodies.Count - 1];
			Vector2 d = last.GlobalPosition - _anchor.GlobalPosition;
			float dist = d.Length();
			if (dist > 0.0001f && last.LinearVelocity.Dot(d / dist) > ReleasePullSpeed)
				ReleaseAnchor();
		}

		for (int iter = 0; iter < ConstraintIterations; iter++)
		{
			// 柄末端 -> 第一节（柄相当于无限重的固定点，只拉动小球）
			ConstrainToPoint(HandleTip(), _bodies[0], 2.0f);
			// 相邻小球
			for (int i = 0; i < _bodies.Count - 1; i++)
				ConstrainPair(_bodies[i], _bodies[i + 1], SegmentLength);
			// 末端 -> 锚。锚卡住后当成不动的固定点，只把末端小球拉过去
			if (_anchor != null && IsInstanceValid(_anchor))
			{
				if (_anchorStuck)
					ConstrainToPoint(_anchor.GlobalPosition, _bodies[_bodies.Count - 1], SegmentLength * MaxStretchRatio);
				else
					ConstrainPair(_bodies[_bodies.Count - 1], _anchor, SegmentLength);
			}
		}
	}

	// 把一节的长度限制在 rest*MaxStretchRatio 以内，超出则按逆质量分摊拉回
	private void ConstrainPair(RigidBody2D a, RigidBody2D b, float rest)
	{
		Vector2 delta = b.GlobalPosition - a.GlobalPosition;
		float dist = delta.Length();
		float maxLen = rest * MaxStretchRatio;
		if (dist <= maxLen || dist < 0.0001f)
			return;
		Vector2 dir = delta / dist;
		float excess = dist - maxLen;
		float wa = 1.0f / a.Mass;
		float wb = 1.0f / b.Mass;
		float wsum = wa + wb;
		a.GlobalPosition += dir * (excess * wa / wsum);
		b.GlobalPosition -= dir * (excess * wb / wsum);
		// 去掉沿链条方向的分离速度，消除弹性回弹
		float vrel = (b.LinearVelocity - a.LinearVelocity).Dot(dir);
		if (vrel > 0.0f)
		{
			a.LinearVelocity += dir * (vrel * wa / wsum);
			b.LinearVelocity -= dir * (vrel * wb / wsum);
		}
	}

	// 把小球限制在离固定点 maxLen 以内（固定点不动，只拉小球）
	private void ConstrainToPoint(Vector2 point, RigidBody2D b, float maxLen)
	{
		Vector2 delta = b.GlobalPosition - point;
		float dist = delta.Length();
		if (dist <= maxLen || dist < 0.0001f)
			return;
		Vector2 dir = delta / dist;
		b.GlobalPosition = point + dir * maxLen;
		float vOut = b.LinearVelocity.Dot(dir);
		if (vOut > 0.0f)
			b.LinearVelocity -= dir * vOut;
	}

	// 根轻尾重：按节点序号从 RootMass 线性过渡到 TailMass
	private void ApplyMassGradient()
	{
		int n = _bodies.Count;
		for (int i = 0; i < n; i++)
		{
			float t = n <= 1 ? 0.0f : (float)i / (n - 1);
			_bodies[i].Mass = Mathf.Lerp(RootMass, TailMass, t);
		}
	}

	// 当前末端的朝向（用来沿着绳子方向继续延长）
	private Vector2 TailDirection()
	{
		Vector2 dir = new Vector2(0, 1);
		if (_bodies.Count >= 2)
		{
			Vector2 d = _bodies[_bodies.Count - 1].GlobalPosition - _bodies[_bodies.Count - 2].GlobalPosition;
			if (d.Length() > 0.001f)
				dir = d.Normalized();
		}
		return dir;
	}

	// 把锚重新钉到指定的末端小球，并挪到它后面一节的位置
	private void ReattachAnchor(RigidBody2D tip, Vector2 dir)
	{
		if (_anchor == null || _anchorJoint == null)
			return;
		// 锚已经卡在墙上时不要挪动它，只把铰链重新接到新的末端
		if (!_anchorStuck)
			_anchor.GlobalPosition = tip.GlobalPosition + dir * SegmentLength;
		_anchorJoint.GlobalPosition = tip.GlobalPosition;
		_anchorJoint.NodeA = _anchorJoint.GetPathTo(tip);
		_anchorJoint.NodeB = _anchorJoint.GetPathTo(_anchor);
	}

	// 在末端实例化一节（复用配置好的 RopeSegment 场景），锚始终留在最后
	private void AddSegment()
	{
		if (SegmentScene == null || _bodies.Count >= _maxSegments)
			return;
		RigidBody2D tip = _bodies[_bodies.Count - 1];
		Vector2 dir = TailDirection();

		RigidBody2D body = SegmentScene.Instantiate<RigidBody2D>();
		AddChild(body);
		body.GlobalPosition = tip.GlobalPosition + dir * SegmentLength;
		_bodies.Add(body);

		// 用 PinJoint2D 把新小球和原末端钉在一起
		PinJoint2D joint = new PinJoint2D();
		AddChild(joint);
		joint.GlobalPosition = tip.GlobalPosition;
		joint.NodeA = joint.GetPathTo(tip);
		joint.NodeB = joint.GetPathTo(body);
		joint.Bias = JointBias;
		_joints.Add(joint);

		// 锚跟到新的末端后面
		ReattachAnchor(body, dir);

		ApplyMassGradient();
	}

	// 从末端移除一节
	private void RemoveSegment()
	{
		if (_bodies.Count <= _minSegments)
			return;
		if (_joints.Count > 0)
		{
			PinJoint2D joint = _joints[_joints.Count - 1];
			_joints.RemoveAt(_joints.Count - 1);
			joint.QueueFree();
		}
		RigidBody2D last = _bodies[_bodies.Count - 1];
		_bodies.RemoveAt(_bodies.Count - 1);
		last.QueueFree();

		// 锚重新钉回新的末端
		ReattachAnchor(_bodies[_bodies.Count - 1], TailDirection());

		ApplyMassGradient();
	}

	// 每帧把物理节点同步到 Line2D。物理节点很少（长节），这里用 Catmull-Rom
	// 在节点之间再细分出很多点，画出顺滑的绳子——纯显示，不加任何物理/碰撞。
	private void UpdateLine()
	{
		// 收集物理控制点（末端接上锚）
		var ctrl = new List<Vector2>();
		foreach (RigidBody2D b in _bodies)
		{
			if (IsInstanceValid(b))
				ctrl.Add(_line.ToLocal(b.GlobalPosition));
		}
		if (_anchor != null && IsInstanceValid(_anchor))
			ctrl.Add(_line.ToLocal(_anchor.GlobalPosition));

		if (ctrl.Count < 3 || VisualSubdivisions <= 1)
		{
			_line.Points = ctrl.ToArray();
			return;
		}

		var pts = new List<Vector2>();
		int n = ctrl.Count;
		for (int i = 0; i < n - 1; i++)
		{
			Vector2 p0 = ctrl[Mathf.Max(i - 1, 0)];
			Vector2 p1 = ctrl[i];
			Vector2 p2 = ctrl[i + 1];
			Vector2 p3 = ctrl[Mathf.Min(i + 2, n - 1)];
			for (int s = 0; s < VisualSubdivisions; s++)
				pts.Add(CatmullRom(p0, p1, p2, p3, (float)s / VisualSubdivisions));
		}
		pts.Add(ctrl[n - 1]);
		_line.Points = pts.ToArray();
	}

	// Catmull-Rom 样条：在 p1、p2 之间按 t(0~1) 插值，用 p0、p3 决定切线，得到顺滑曲线
	private static Vector2 CatmullRom(Vector2 p0, Vector2 p1, Vector2 p2, Vector2 p3, float t)
	{
		float t2 = t * t;
		float t3 = t2 * t;
		return 0.5f * (
			(2.0f * p1) +
			(-p0 + p2) * t +
			(2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
			(-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
	}
}
