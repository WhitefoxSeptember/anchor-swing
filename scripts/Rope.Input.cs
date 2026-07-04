using Godot;

// Rope 的输入处理部分（拆到单独文件，和 Rope.cs 同属一个 partial class）：
// - 右键：把卡在墙上的锚垂直弹出
// - 滚轮上/下：在末端增 / 减一节绳子（甩玩家模式下由 WheelEnabled 关掉）
public partial class Rope : Node2D
{
	public override void _UnhandledInput(InputEvent @event)
	{
		if (@event is InputEventMouseButton mb && mb.Pressed)
		{
			if (mb.ButtonIndex == MouseButton.Right)
				EjectAnchor();   // save：仅在锚卡墙时把它垂直弹出
			else if (WheelEnabled && mb.ButtonIndex == MouseButton.WheelUp)
				AddSegment();
			else if (WheelEnabled && mb.ButtonIndex == MouseButton.WheelDown)
				RemoveSegment();
		}
	}
}
