using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.PolyScope;

public enum SkillFlowNodeKind
{
    MoveJ, MoveL, MoveJRel, MoveLRel, ArcStart, ArcSwitch, ArcEnd, WeaveSet,
    LocatePart6D, WaitInput, WaitSec, GripperAction, IfCondition, WhileBounded,
    MoveCirc, MoveSlin, MovePtpSpline
}

public sealed class SkillFlowTreeNode
{
    public string NodeId { get; set; } = "";
    public SkillFlowNodeKind Kind { get; set; }
    public string Label { get; set; } = "";
    public double[]? TargetQRad { get; set; }
    public double[]? TargetQDeg { get; set; }
    public double[]? TargetXyzRpyMmRad { get; set; }
    public double[]? AuxXyzRpyMmRad { get; set; }
    public bool UseRtcp { get; set; }
    public byte ExAxIgnoreMask { get; set; }
    public double SpeedMmS { get; set; } = 100.0;
    public double VelScale { get; set; } = 0.25;
    public double CDisMm { get; set; }
    public string RecipeId { get; set; } = "mig_steel_default";
    public string WeavePattern { get; set; } = "NONE";
    public double WeaveAmplitudeMm { get; set; }
    public double WeaveWavelengthMm { get; set; } = 8.0;
    public int IoPin { get; set; } = 1;
    public bool IoValue { get; set; } = true;
    public double WaitSec { get; set; } = 0.2;
    public double TimeoutSec { get; set; } = 5.0;
    public string PerceptionOp { get; set; } = "LOCATE_6D";
    public string TargetId { get; set; } = "part_1";
    public string FrameId { get; set; } = "workpiece";
    public uint MaxLoopIterations { get; set; } = 1;
    public int ConditionInPin { get; set; } = 1;
    public bool ConditionExpectedVal { get; set; } = true;
    public bool IsExecutingHighlighted { get; set; }
    public List<SkillFlowTreeNode> Children { get; } = [];
    public List<SkillFlowTreeNode> ElseChildren { get; } = [];
}

/// <summary>
/// UR PolyScope-style drag-and-drop SkillFlow tree matching 100% of SkillFlowFrontendCompiler.cpp (skill-flow/1.0).
/// Enforces 1..35 ASCII node_id, nesting <= 32, bounded while loops, balanced arc_start/arc_end, cycle-safe moves,
/// and live execution highlight from SourceSpanDto.NodeId.
/// </summary>
public sealed class SkillFlowTreeModel
{
    public const string SchemaVersion = "skill-flow/1.0";
    public const int MaxNestingDepth = 32, MaxNodeIdLength = 35;
    public const uint MaxBoundedLoopIter = 1_000_000u;
    public const double MaxCoordAbs = 1_000_000.0;

    private static readonly HashSet<string> ValidWeavePatterns = new(StringComparer.OrdinalIgnoreCase)
        { "NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT" };

    public string ProgramId { get; set; } = "cobot_skill_prog";
    public string ModuleName { get; set; } = "COBOT_MAIN";
    public List<SkillFlowTreeNode> RootNodes { get; } = [];
    public string? ActiveExecutingNodeId { get; private set; }

    public bool InsertNode(SkillFlowTreeNode node, string? parentNodeId = null, int index = -1, bool intoElse = false)
    {
        if (node is null) return false;
        var dst = ResolveTargetList(parentNodeId, intoElse, out int depth);
        if (dst is null || depth + ComputeSubtreeHeight(node) > MaxNestingDepth) return false;
        var subIds = new HashSet<string>(StringComparer.Ordinal);
        if (!CollectValidSubtreeIds(node, subIds)) return false;
        foreach (var id in subIds) if (FindNode(id) is not null) return false;
        int idx = index < 0 || index > dst.Count ? dst.Count : index;
        dst.Insert(idx, node);
        return true;
    }

    public bool RemoveNode(string nodeId) => TryDetachNode(RootNodes, nodeId, out _);

    public bool MoveNode(string nodeId, string? targetParentId, int targetIndex, bool intoElse = false)
    {
        if (string.IsNullOrWhiteSpace(nodeId) || string.Equals(nodeId, targetParentId, StringComparison.Ordinal)) return false;
        var moving = FindNode(nodeId);
        if (moving is null) return false;
        if (!string.IsNullOrWhiteSpace(targetParentId) && IsDescendant(moving, targetParentId)) return false;
        var dstPreview = ResolveTargetList(targetParentId, intoElse, out int depth);
        if (dstPreview is null || depth + ComputeSubtreeHeight(moving) > MaxNestingDepth) return false;
        if (!TryDetachNode(RootNodes, nodeId, out var detached) || detached is null) return false;
        var dst = ResolveTargetList(targetParentId, intoElse, out _)!;
        int idx = targetIndex < 0 || targetIndex > dst.Count ? dst.Count : targetIndex;
        dst.Insert(idx, detached);
        return true;
    }

    public SkillFlowTreeNode? FindNode(string nodeId) => FindInList(RootNodes, nodeId);

    public bool ApplyActiveSpan(in SourceSpanDto activeSpan)
    {
        string target = activeSpan.NodeId ?? "";
        ActiveExecutingNodeId = string.IsNullOrEmpty(target) ? null : target;
        return ClearAndHighlight(RootNodes, target);
    }

    public (bool Valid, string ErrorCode, string Detail) Validate()
    {
        if (RootNodes.Count == 0) return (false, "EMPTY_NODES", "SkillFlow must contain at least one node.");
        var seen = new HashSet<string>(StringComparer.Ordinal);
        bool insideSeam = false;
        var res = ValidateList(RootNodes, 0, seen, ref insideSeam);
        if (!res.Valid) return res;
        return insideSeam ? (false, "UNCLOSED_SEAM", "Unclosed arc_start at end of SkillFlow.") : (true, "OK", "");
    }

    public string SerializeToSkillFlowJson()
    {
        var (ok, code, detail) = Validate();
        if (!ok) throw new InvalidOperationException($"SkillFlow validation failed ({code}): {detail}");
        var root = new JsonObject
        {
            ["schema_version"] = SchemaVersion,
            ["program_id"] = string.IsNullOrWhiteSpace(ProgramId) ? "cobot_skill_prog" : ProgramId,
            ["module_name"] = string.IsNullOrWhiteSpace(ModuleName) ? "COBOT_MAIN" : ModuleName,
            ["nodes"] = SerializeList(RootNodes)
        };
        return root.ToJsonString();
    }

    public static SkillFlowTreeModel DeserializeFromSkillFlowJson(string json)
    {
        if (string.IsNullOrWhiteSpace(json)) throw new InvalidDataException("SkillFlow JSON is empty.");
        JsonNode? parsed;
        try { parsed = JsonNode.Parse(json); }
        catch (JsonException ex) { throw new InvalidDataException("Malformed SkillFlow JSON.", ex); }
        var doc = parsed as JsonObject ?? throw new InvalidDataException("Malformed SkillFlow JSON object.");
        if (ReqStr(doc, "schema_version") != SchemaVersion) throw new InvalidDataException("Expected schema_version skill-flow/1.0.");
        var nodesArr = doc["nodes"] as JsonArray ?? throw new InvalidDataException("Missing nodes array.");
        var model = new SkillFlowTreeModel
        {
            ProgramId = OptStr(doc, "program_id", "cobot_skill_prog"),
            ModuleName = OptStr(doc, "module_name", "COBOT_MAIN")
        };
        ParseList(nodesArr, model.RootNodes, 0);
        var (ok, code, det) = model.Validate();
        if (!ok) throw new InvalidDataException($"Invalid SkillFlow ({code}): {det}");
        return model;
    }

    public static bool IsMotionKind(SkillFlowNodeKind kind) =>
        kind is SkillFlowNodeKind.MoveJ or SkillFlowNodeKind.MoveL or SkillFlowNodeKind.MoveJRel or SkillFlowNodeKind.MoveLRel
            or SkillFlowNodeKind.MoveCirc or SkillFlowNodeKind.MoveSlin or SkillFlowNodeKind.MovePtpSpline;

    public static bool IsValidNodeId(string? id)
    {
        if (string.IsNullOrEmpty(id) || id.Length > MaxNodeIdLength) return false;
        foreach (char c in id) if (c < 0x21 || c > 0x7E) return false;
        return true;
    }

    private (bool Valid, string Code, string Detail) ValidateList(List<SkillFlowTreeNode> list, int depth, HashSet<string> seen, ref bool insideSeam)
    {
        if (depth > MaxNestingDepth) return (false, "MAX_NESTING_DEPTH", "Nesting exceeds 32.");
        foreach (var n in list)
        {
            if (!IsValidNodeId(n.NodeId)) return (false, "BAD_NODE_ID", $"Invalid node_id '{n.NodeId}'.");
            if (!seen.Add(n.NodeId)) return (false, "DUPLICATE_NODE_ID", $"Duplicate node_id '{n.NodeId}'.");
            switch (n.Kind)
            {
                case var mk when IsMotionKind(mk):
                    if (!IsBoundedPos(n.SpeedMmS) || !IsBoundedNonNeg(n.CDisMm) || !IsBoundedPos(n.VelScale))
                        return (false, "BAD_MOTION_PARAM", $"Invalid motion params on '{n.NodeId}'.");
                    if (!HasValidTarget(n)) return (false, "MISSING_TARGET", $"Node '{n.NodeId}' missing finite target.");
                    if (mk == SkillFlowNodeKind.MoveCirc && !IsFiniteBoundedArr(n.AuxXyzRpyMmRad, 6))
                        return (false, "BAD_CIRC_AUX", $"Node '{n.NodeId}' requires finite 6-element aux_xyz_rpy_mm_rad.");
                    break;
                case SkillFlowNodeKind.ArcStart:
                    if (insideSeam) return (false, "ARC_STATE_ERR", $"Nested arc_start on '{n.NodeId}'.");
                    insideSeam = true; break;
                case SkillFlowNodeKind.ArcEnd:
                    if (!insideSeam) return (false, "ARC_STATE_ERR", $"Unmatched arc_end on '{n.NodeId}'.");
                    insideSeam = false; break;
                case SkillFlowNodeKind.ArcSwitch:
                    if (string.IsNullOrWhiteSpace(n.RecipeId)) return (false, "BAD_ARCSWITCH", "Missing recipe_id.");
                    break;
                case SkillFlowNodeKind.WeaveSet:
                    if (string.IsNullOrEmpty(n.WeavePattern) || !ValidWeavePatterns.Contains(n.WeavePattern) ||
                        !IsBoundedNonNeg(n.WeaveAmplitudeMm) || !IsBoundedPos(n.WeaveWavelengthMm))
                        return (false, "BAD_WEAVE", $"Invalid weave on '{n.NodeId}'.");
                    break;
                case SkillFlowNodeKind.WaitSec:
                    if (!IsBoundedNonNeg(n.WaitSec)) return (false, "BAD_WAIT_SEC", "Invalid wait_sec.");
                    break;
                case SkillFlowNodeKind.WaitInput or SkillFlowNodeKind.GripperAction:
                    if (n.IoPin is < 1 or > 4096 || !IsBoundedPos(n.TimeoutSec)) return (false, "BAD_IO_PIN", "Invalid I/O pin/timeout.");
                    break;
                case SkillFlowNodeKind.LocatePart6D:
                    if (n.PerceptionOp is not ("LOCATE_6D" or "ANALYZE_GROOVE" or "INSPECT_BEAD")) return (false, "BAD_PERC_OP", "Invalid perception op.");
                    break;
                case SkillFlowNodeKind.WhileBounded:
                    if (n.MaxLoopIterations is 0 or > MaxBoundedLoopIter || n.ConditionInPin is < 1 or > 4096) return (false, "UNBOUNDED_WHILE", "while requires bounded iterations.");
                    var wr = ValidateList(n.Children, depth + 1, seen, ref insideSeam);
                    if (!wr.Valid) return wr;
                    break;
                case SkillFlowNodeKind.IfCondition:
                    if (n.ConditionInPin is < 1 or > 4096) return (false, "BAD_IF", "Invalid condition pin.");
                    bool thenSeam = insideSeam, elseSeam = insideSeam;
                    var tr = ValidateList(n.Children, depth + 1, seen, ref thenSeam); if (!tr.Valid) return tr;
                    if (n.ElseChildren.Count > 0) { var er = ValidateList(n.ElseChildren, depth + 1, seen, ref elseSeam); if (!er.Valid) return er; insideSeam = thenSeam || elseSeam; }
                    else insideSeam = thenSeam;
                    break;
            }
        }
        return (true, "OK", "");
    }

    private static bool IsFiniteBoundedArr(double[]? a, int len1, int len2 = -1) =>
        a is not null && (a.Length == len1 || (len2 > 0 && a.Length == len2)) &&
        a.All(v => double.IsFinite(v) && Math.Abs(v) <= MaxCoordAbs);

    private static bool HasValidTarget(SkillFlowTreeNode n) =>
        n.TargetQRad is not null ? IsFiniteBoundedArr(n.TargetQRad, 6, 11) :
        n.TargetQDeg is not null ? IsFiniteBoundedArr(n.TargetQDeg, 6) :
        IsFiniteBoundedArr(n.TargetXyzRpyMmRad, 6);

    private static JsonArray SerializeList(List<SkillFlowTreeNode> list)
    {
        var arr = new JsonArray();
        foreach (var n in list)
        {
            var o = new JsonObject { ["node_id"] = n.NodeId };
            switch (n.Kind)
            {
                case var mk when IsMotionKind(mk):
                    o["type"] = mk switch
                    {
                        SkillFlowNodeKind.MoveJ => "ptp", SkillFlowNodeKind.MoveL => "lin",
                        SkillFlowNodeKind.MoveJRel => "ptp_rel", SkillFlowNodeKind.MoveLRel => "lin_rel",
                        SkillFlowNodeKind.MoveCirc => "circ", SkillFlowNodeKind.MoveSlin => "slin",
                        _ => "ptp_spline"
                    };
                    o["speed_mm_s"] = n.SpeedMmS; o["vel_scale"] = n.VelScale; o["c_dis_mm"] = n.CDisMm;
                    if (n.UseRtcp) o["use_rtcp"] = true;
                    if (n.ExAxIgnoreMask != 0) o["ex_ax_ignore_mask"] = n.ExAxIgnoreMask;
                    if (n.TargetQRad is not null) o["target_q_rad"] = ToJsonArr(n.TargetQRad);
                    else if (n.TargetQDeg is not null) o["target_q_deg"] = ToJsonArr(n.TargetQDeg);
                    else o["target_xyz_rpy_mm_rad"] = ToJsonArr(n.TargetXyzRpyMmRad!);
                    if (mk == SkillFlowNodeKind.MoveCirc) o["aux_xyz_rpy_mm_rad"] = ToJsonArr(n.AuxXyzRpyMmRad!);
                    break;
                case SkillFlowNodeKind.ArcStart: o["type"] = "arc_start"; o["recipe_id"] = n.RecipeId; break;
                case SkillFlowNodeKind.ArcSwitch: o["type"] = "arc_switch"; o["recipe_id"] = n.RecipeId; break;
                case SkillFlowNodeKind.ArcEnd: o["type"] = "arc_end"; break;
                case SkillFlowNodeKind.WeaveSet: o["type"] = "weave_set"; o["pattern"] = n.WeavePattern.ToUpperInvariant(); o["amplitude_mm"] = n.WeaveAmplitudeMm; o["wavelength_mm"] = n.WeaveWavelengthMm; break;
                case SkillFlowNodeKind.WaitSec: o["type"] = "wait_sec"; o["wait_sec"] = n.WaitSec; break;
                case SkillFlowNodeKind.WaitInput: o["type"] = "wait_in"; o["pin"] = n.IoPin; o["val"] = n.IoValue; o["timeout_sec"] = n.TimeoutSec; break;
                case SkillFlowNodeKind.GripperAction: o["type"] = "set_out"; o["pin"] = n.IoPin; o["val"] = n.IoValue; break;
                case SkillFlowNodeKind.LocatePart6D: o["type"] = "perception_call"; o["op"] = n.PerceptionOp; o["target_id"] = n.TargetId; o["frame_id"] = n.FrameId; break;
                case SkillFlowNodeKind.IfCondition:
                    o["type"] = "if"; o["cond"] = new JsonObject { ["in_pin"] = n.ConditionInPin, ["expected_val"] = n.ConditionExpectedVal };
                    o["then_nodes"] = SerializeList(n.Children); if (n.ElseChildren.Count > 0) o["else_nodes"] = SerializeList(n.ElseChildren); break;
                case SkillFlowNodeKind.WhileBounded:
                    o["type"] = "while"; o["max_loop_iterations"] = n.MaxLoopIterations;
                    o["cond"] = new JsonObject { ["in_pin"] = n.ConditionInPin, ["expected_val"] = n.ConditionExpectedVal };
                    o["body_nodes"] = SerializeList(n.Children); break;
            }
            arr.Add(o);
        }
        return arr;
    }

    private static void ParseList(JsonArray arr, List<SkillFlowTreeNode> dst, int depth)
    {
        if (depth > MaxNestingDepth) throw new InvalidDataException("SkillFlow nesting exceeds 32.");
        foreach (var item in arr)
        {
            var o = item as JsonObject ?? throw new InvalidDataException("Node must be object.");
            string tp = ReqStr(o, "type");
            string nid = ReqStr(o, "node_id");
            var nd = new SkillFlowTreeNode { NodeId = nid, Label = tp };
            switch (tp)
            {
                case "ptp" or "lin" or "ptp_rel" or "lin_rel" or "circ" or "slin" or "ptp_spline":
                    nd.Kind = tp switch
                    {
                        "ptp" => SkillFlowNodeKind.MoveJ, "lin" => SkillFlowNodeKind.MoveL,
                        "ptp_rel" => SkillFlowNodeKind.MoveJRel, "lin_rel" => SkillFlowNodeKind.MoveLRel,
                        "circ" => SkillFlowNodeKind.MoveCirc, "slin" => SkillFlowNodeKind.MoveSlin,
                        _ => SkillFlowNodeKind.MovePtpSpline
                    };
                    nd.SpeedMmS = OptFin(o, "speed_mm_s", 100.0); nd.VelScale = OptFin(o, "vel_scale", 0.25); nd.CDisMm = OptFin(o, "c_dis_mm", 0.0);
                    nd.UseRtcp = OptBool(o, "use_rtcp", false);
                    if (o.ContainsKey("ex_ax_ignore_mask"))
                    {
                        uint em = ReqU32(o, "ex_ax_ignore_mask");
                        if (em > 255) throw new InvalidDataException("Invalid ex_ax_ignore_mask.");
                        nd.ExAxIgnoreMask = (byte)em;
                    }
                    if (o.ContainsKey("target_q_rad"))
                        nd.TargetQRad = ReadArr(o["target_q_rad"] as JsonArray ?? throw new InvalidDataException("Invalid target_q_rad array."));
                    else if (o.ContainsKey("target_q_deg"))
                        nd.TargetQDeg = ReadArr(o["target_q_deg"] as JsonArray ?? throw new InvalidDataException("Invalid target_q_deg array."));
                    else if (o.ContainsKey("target_xyz_rpy_mm_rad"))
                        nd.TargetXyzRpyMmRad = ReadArr(o["target_xyz_rpy_mm_rad"] as JsonArray ?? throw new InvalidDataException("Invalid target_xyz_rpy_mm_rad array."));
                    else throw new InvalidDataException("Motion node missing target array.");
                    if (o.ContainsKey("aux_xyz_rpy_mm_rad"))
                        nd.AuxXyzRpyMmRad = ReadArr(o["aux_xyz_rpy_mm_rad"] as JsonArray ?? throw new InvalidDataException("Invalid aux_xyz_rpy_mm_rad array."));
                    break;
                case "arc_start": nd.Kind = SkillFlowNodeKind.ArcStart; nd.RecipeId = OptStr(o, "recipe_id", "mig_steel_default"); break;
                case "arc_switch": nd.Kind = SkillFlowNodeKind.ArcSwitch; nd.RecipeId = ReqStr(o, "recipe_id"); break;
                case "arc_end": nd.Kind = SkillFlowNodeKind.ArcEnd; break;
                case "weave_set": nd.Kind = SkillFlowNodeKind.WeaveSet; nd.WeavePattern = OptStr(o, "pattern", "NONE"); nd.WeaveAmplitudeMm = OptFin(o, "amplitude_mm", 0.0); nd.WeaveWavelengthMm = OptFin(o, "wavelength_mm", 8.0); break;
                case "wait_sec": nd.Kind = SkillFlowNodeKind.WaitSec; nd.WaitSec = ReqFin(o, "wait_sec"); break;
                case "wait_in": nd.Kind = SkillFlowNodeKind.WaitInput; nd.IoPin = ReqInt(o, "pin"); nd.IoValue = OptBool(o, "val", true); nd.TimeoutSec = OptFin(o, "timeout_sec", 5.0); break;
                case "set_out": nd.Kind = SkillFlowNodeKind.GripperAction; nd.IoPin = ReqInt(o, "pin"); nd.IoValue = OptBool(o, "val", true); nd.TimeoutSec = OptFin(o, "timeout_sec", 5.0); break;
                case "perception_call": nd.Kind = SkillFlowNodeKind.LocatePart6D; nd.PerceptionOp = ReqStr(o, "op"); nd.TargetId = OptStr(o, "target_id", ""); nd.FrameId = OptStr(o, "frame_id", ""); break;
                case "if":
                    nd.Kind = SkillFlowNodeKind.IfCondition;
                    var ifCond = o["cond"] as JsonObject ?? throw new InvalidDataException("if missing cond object.");
                    nd.ConditionInPin = ReqInt(ifCond, "in_pin"); nd.ConditionExpectedVal = OptBool(ifCond, "expected_val", true);
                    if (o["then_nodes"] is not JsonArray thenArr) throw new InvalidDataException("if missing then_nodes array.");
                    ParseList(thenArr, nd.Children, depth + 1);
                    if (o.ContainsKey("else_nodes"))
                    {
                        if (o["else_nodes"] is not JsonArray ea) throw new InvalidDataException("if else_nodes must be array.");
                        ParseList(ea, nd.ElseChildren, depth + 1);
                    }
                    break;
                case "while":
                    nd.Kind = SkillFlowNodeKind.WhileBounded;
                    nd.MaxLoopIterations = ReqU32(o, "max_loop_iterations");
                    var wCond = o["cond"] as JsonObject ?? throw new InvalidDataException("while missing cond object.");
                    nd.ConditionInPin = ReqInt(wCond, "in_pin"); nd.ConditionExpectedVal = OptBool(wCond, "expected_val", true);
                    if (o["body_nodes"] is not JsonArray bodyArr) throw new InvalidDataException("while missing body_nodes array.");
                    ParseList(bodyArr, nd.Children, depth + 1);
                    break;
                default: throw new InvalidDataException($"Unknown SkillFlow node type '{tp}'.");
            }
            dst.Add(nd);
        }
    }

    private List<SkillFlowTreeNode>? ResolveTargetList(string? parentId, bool intoElse, out int depth)
    {
        depth = 0;
        if (string.IsNullOrWhiteSpace(parentId)) return RootNodes;
        var p = FindWithDepth(RootNodes, parentId, 0, out int d);
        if (p is null || p.Kind is not (SkillFlowNodeKind.IfCondition or SkillFlowNodeKind.WhileBounded)) return null;
        depth = d + 1;
        return intoElse && p.Kind == SkillFlowNodeKind.IfCondition ? p.ElseChildren : p.Children;
    }

    private static SkillFlowTreeNode? FindInList(List<SkillFlowTreeNode> list, string id) => FindWithDepth(list, id, 0, out _);
    private static SkillFlowTreeNode? FindWithDepth(List<SkillFlowTreeNode> list, string id, int depth, out int foundDepth)
    {
        foreach (var n in list)
        {
            if (string.Equals(n.NodeId, id, StringComparison.Ordinal)) { foundDepth = depth; return n; }
            if (FindWithDepth(n.Children, id, depth + 1, out foundDepth) is { } c) return c;
            if (FindWithDepth(n.ElseChildren, id, depth + 1, out foundDepth) is { } e) return e;
        }
        foundDepth = -1; return null;
    }
    private static bool TryDetachNode(List<SkillFlowTreeNode> list, string id, out SkillFlowTreeNode? removed)
    {
        for (int i = 0; i < list.Count; i++)
        {
            if (string.Equals(list[i].NodeId, id, StringComparison.Ordinal)) { removed = list[i]; list.RemoveAt(i); return true; }
            if (TryDetachNode(list[i].Children, id, out removed) || TryDetachNode(list[i].ElseChildren, id, out removed)) return true;
        }
        removed = null; return false;
    }
    private static bool IsDescendant(SkillFlowTreeNode root, string candidateId) => FindInList(root.Children, candidateId) is not null || FindInList(root.ElseChildren, candidateId) is not null;
    private static int ComputeSubtreeHeight(SkillFlowTreeNode n)
    {
        int baseH = n.Kind is SkillFlowNodeKind.IfCondition or SkillFlowNodeKind.WhileBounded ? 1 : 0;
        int cH = n.Children.Count == 0 ? baseH : 1 + n.Children.Max(ComputeSubtreeHeight);
        int eH = n.ElseChildren.Count == 0 ? baseH : 1 + n.ElseChildren.Max(ComputeSubtreeHeight);
        return Math.Max(cH, eH);
    }
    private static bool ClearAndHighlight(List<SkillFlowTreeNode> list, string targetId)
    {
        bool matched = false;
        foreach (var n in list)
        {
            bool hit = !string.IsNullOrEmpty(targetId) && string.Equals(n.NodeId, targetId, StringComparison.Ordinal);
            n.IsExecutingHighlighted = hit; matched |= hit;
            matched |= ClearAndHighlight(n.Children, targetId);
            matched |= ClearAndHighlight(n.ElseChildren, targetId);
        }
        return matched;
    }
    private static JsonArray ToJsonArr(double[] a) { var j = new JsonArray(); foreach (var v in a) j.Add(v); return j; }
    private static double[] ReadArr(JsonArray a)
    {
        var arr = new double[a.Count];
        for (int i = 0; i < a.Count; i++)
        {
            if (a[i] is not JsonValue jv || !TryNum(jv, out double d) || !double.IsFinite(d))
                throw new InvalidDataException("SkillFlow numeric array element must be finite number.");
            arr[i] = d;
        }
        return arr;
    }

    private static bool IsBoundedPos(double v) => double.IsFinite(v) && v > 0.0 && v <= MaxCoordAbs;
    private static bool IsBoundedNonNeg(double v) => double.IsFinite(v) && v >= 0.0 && v <= MaxCoordAbs;

    private static bool CollectValidSubtreeIds(SkillFlowTreeNode n, HashSet<string> ids)
    {
        if (!IsValidNodeId(n.NodeId) || !ids.Add(n.NodeId)) return false;
        foreach (var c in n.Children) if (!CollectValidSubtreeIds(c, ids)) return false;
        foreach (var e in n.ElseChildren) if (!CollectValidSubtreeIds(e, ids)) return false;
        return true;
    }

    private static string ReqStr(JsonObject o, string k) =>
        o[k] is JsonValue jv && jv.TryGetValue(out string? s) && s is not null ? s : throw new InvalidDataException($"Missing or invalid string '{k}'.");
    private static string OptStr(JsonObject o, string k, string def) =>
        !o.ContainsKey(k) ? def : (o[k] is JsonValue jv && jv.TryGetValue(out string? s) && s is not null ? s : throw new InvalidDataException($"Invalid string '{k}'."));
    private static double ReqFin(JsonObject o, string k) =>
        o[k] is JsonValue jv && TryNum(jv, out double d) && double.IsFinite(d) ? d : throw new InvalidDataException($"Missing or non-finite number '{k}'.");
    private static double OptFin(JsonObject o, string k, double def) =>
        !o.ContainsKey(k) ? def : (o[k] is JsonValue jv && TryNum(jv, out double d) && double.IsFinite(d) ? d : throw new InvalidDataException($"Non-finite number '{k}'."));
    private static int ReqInt(JsonObject o, string k) =>
        o[k] is JsonValue jv && ((jv.TryGetValue(out int i)) || (jv.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue && (i = (int)l) == l))
            ? i : throw new InvalidDataException($"Missing or invalid integer '{k}'.");
    private static uint ReqU32(JsonObject o, string k)
    {
        if (o[k] is not JsonValue jv) throw new InvalidDataException($"Missing integer '{k}'.");
        if (jv.TryGetValue(out uint u)) return u;
        if (jv.TryGetValue(out int i) && i >= 0) return (uint)i;
        if (jv.TryGetValue(out ulong ul) && ul <= uint.MaxValue) return (uint)ul;
        if (jv.TryGetValue(out long l) && l is >= 0 and <= uint.MaxValue) return (uint)l;
        throw new InvalidDataException($"Invalid uint '{k}'.");
    }
    private static bool OptBool(JsonObject o, string k, bool def) =>
        !o.ContainsKey(k) ? def : (o[k] is JsonValue jv && jv.TryGetValue(out bool b) ? b : throw new InvalidDataException($"Invalid bool '{k}'."));
    private static bool TryNum(JsonValue jv, out double v)
    {
        if (jv.TryGetValue(out double d)) { v = d; return true; }
        if (jv.TryGetValue(out float f)) { v = f; return true; }
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out long l)) { v = l; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out decimal m)) { v = (double)m; return true; }
        v = double.NaN; return false;
    }
}
