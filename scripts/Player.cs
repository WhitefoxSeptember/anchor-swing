using Godot;

// 玩家。
//
// 两件事：
// 1) 碰墙卡住（就地冻结，【没有拖拽力解锁】，卡住后不再摆动）。
// 2) 当锚卡在墙上时，长按鼠标左键进入"甩玩家"模式：
//    - 摄像机聚焦到锚
//    - 改为让玩家绕着锚摆动（由 Rope 负责）
//    - 此时禁用滚轮增减节数
//    松开左键后退出该模式，摄像机平滑返回玩家。
//
// 说明：玩家的真实位置就是绳子的支点（Rope.PlayerPoint）。这里让玩家的
// 贴图和碰撞探测区跟随支点，所以“甩玩家”时能看到玩家绕锚摆动。
public partial class Player : Node2D
{
	[Export] public float LongPressTime { get; set; } = 0.15f;   // 左键按住多久算"长按"
	[Export] public float CameraLerp { get; set; } = 8.0f;       // 摄像机聚焦 / 返回的平滑速度

	private Rope _rope;
	private Node2D _sprite;
	private Area2D _hitbox;
	private Camera2D _camera;

	private bool _stuck;
	private float _lmbHeld;

	public bool Stuck => _stuck;

	public override void _Ready()
	{
		_rope = GetNodeOrNull<Rope>("Rope");
		_sprite = GetNodeOrNull<Node2D>("Sprite2D");
		_hitbox = GetNodeOrNull<Area2D>("PlayerHitbox");
		_camera = GetViewport().GetCamera2D();
		if (_hitbox != null)
			_hitbox.BodyEntered += OnHitboxBodyEntered;
	}

	public override void _PhysicsProcess(double delta)
	{
		if (_rope == null)
			return;

		// 长按检测
		if (Input.IsMouseButtonPressed(MouseButton.Left))
			_lmbHeld += (float)delta;
		else
			_lmbHeld = 0.0f;
		bool longPress = _lmbHeld >= LongPressTime;

		// 只有"锚已卡墙 + 长按 + 玩家自己没卡墙"时才进入甩玩家模式
		bool playerSwing = _rope.AnchorStuck && longPress && !_stuck;
		_rope.PlayerSwingMode = playerSwing;
		_rope.WheelEnabled = !playerSwing;   // 甩玩家时禁用滚轮

		// 让玩家的贴图和碰撞探测跟随支点（=玩家位置）
		Vector2 p = _rope.PlayerPoint;
		if (_sprite != null)
			_sprite.GlobalPosition = p;
		if (_hitbox != null)
			_hitbox.GlobalPosition = p;
	}

	public override void _Process(double delta)
	{
		if (_camera == null || _rope == null)
			return;
		// 甩玩家时聚焦锚，否则聚焦玩家；平滑过渡
		Vector2 target = _rope.PlayerSwingMode ? _rope.AnchorFocusPoint : _rope.PlayerPoint;
		float t = 1.0f - Mathf.Exp(-CameraLerp * (float)delta);
		_camera.GlobalPosition = _camera.GlobalPosition.Lerp(target, t);
	}

	// 碰到墙（StaticBody2D，墙层）就卡住；卡住后不再摆动，也不会自动解锁。
	// 只有在"甩玩家"过程中撞上墙才算数——否则出生点就贴着墙会被误判为卡住，
	// 导致长按左键甩玩家一直用不了。
	private void OnHitboxBodyEntered(Node2D body)
	{
		if (_stuck || _rope == null || !_rope.PlayerSwingMode)
			return;
		_stuck = true;
	}

	// 需要时手动松开（比如以后加个按键触发）；不会自动发生
	public void Release()
	{
		_stuck = false;
	}
}
