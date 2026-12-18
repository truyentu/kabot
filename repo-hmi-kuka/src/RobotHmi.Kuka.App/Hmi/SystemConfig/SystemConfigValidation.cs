using System.Globalization;
using System.Text.RegularExpressions;

namespace RobotController.UI.Hmi.SystemConfig;

public static partial class SystemConfigValidation
{
    [GeneratedRegex(@"^\$[A-Za-z_][A-Za-z0-9_]{0,47}(\.[A-Za-z_][A-Za-z0-9_]{0,31})?$", RegexOptions.CultureInvariant)]
    private static partial Regex SysvarRegex();

    [GeneratedRegex(@"^/R1/([A-Za-z_][A-Za-z0-9_-]{0,63})/([A-Za-z_][A-Za-z0-9_]{0,63})$", RegexOptions.CultureInvariant)]
    private static partial Regex UserVarRegex();

    private static readonly (string Id, string Role, uint NetHost, uint MaskHost, string Cidr)[] ReservedSubnets =
    [
        ("nic_ecat", "EtherCAT", 0x0A0A0000u, 0xFFFFFF00u, "10.10.0.0/24"),
        ("nic_scan", "Scanner", 0x0A0A0100u, 0xFFFFFF00u, "10.10.1.0/24"),
        ("loopback_sim", "Loopback SIM", 0x7F000000u, 0xFF000000u, "127.0.0.0/8")
    ];

    public static bool IsSupportedRole(string role) => role is "Operator" or "Expert";

    public static string ValidateVariablePath(string rawPath)
    {
        var path = rawPath?.Trim() ?? "";
        if (path.Length is < 1 or > 140)
            return "Variable path must be 1..140 characters";
        if (path.Any(c => c <= 0x20 || c >= 0x7F))
            return "Variable path must not contain spaces or non-ASCII characters";
        if (path[0] == '$')
        {
            return SysvarRegex().IsMatch(path)
                ? ""
                : "System variable syntax invalid; expected $NAME or $STRUCT.FIELD without brackets";
        }
        if (path.StartsWith("/R1/", StringComparison.Ordinal))
        {
            return UserVarRegex().IsMatch(path)
                ? ""
                : "User variable must be /R1/<Program>/<Variable> with no intermediate folder and no .src/.dat extension";
        }
        return "Variable path must start with '$' or '/R1/<Program>/<Variable>'";
    }

    internal static IReadOnlyList<SystemValidationError> ValidateVariableGroups(IReadOnlyList<MutableVariableGroup> groups)
    {
        var errs = new List<SystemValidationError>();
        if (groups.Count is < 1 or > 10)
        {
            errs.Add(new("groups", "Variable overview requires 1..10 groups"));
            return errs;
        }

        var groupNames = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
        for (int gi = 0; gi < groups.Count; gi++)
        {
            var g = groups[gi];
            var gname = g.Name.Trim();
            if (gname.Length is < 1 or > 32)
                errs.Add(new($"group[{gi}].name", "Group name must be 1..32 characters"));
            else if (!groupNames.Add(gname))
                errs.Add(new($"group[{gi}].name", $"Duplicate group name '{gname}'"));

            if (!IsSupportedRole(g.VisibleRole) || !IsSupportedRole(g.EditableRole))
                errs.Add(new($"group[{gi}].role", "Visible/Editable role must be Operator or Expert"));

            if (!int.TryParse(g.ColWidthMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var cw) || cw < 20 || cw > 300)
                errs.Add(new("col_width_mm", $"Group '{gname}' column width must be integer 20..300 mm (no silent clamping)"));

            if (!int.TryParse(g.RowHeightMmText.Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out var rh) || rh < 16 || rh > 120)
                errs.Add(new("row_height_mm", $"Group '{gname}' row height must be integer 16..120 mm (no silent clamping)"));

            if (g.Rows.Count > 25)
                errs.Add(new($"group[{gi}].rows", $"Group '{gname}' exceeds max 25 variables"));

            for (int ri = 0; ri < g.Rows.Count; ri++)
            {
                var r = g.Rows[ri];
                if (r.Name.Trim().Length is < 1 or > 48)
                    errs.Add(new("row_name", $"Row #{ri + 1} in '{gname}' requires display name (1..48 chars)"));
                var pathErr = ValidateVariablePath(r.Path);
                if (!string.IsNullOrEmpty(pathErr))
                    errs.Add(new("row_path", $"Row #{ri + 1} in '{gname}': {pathErr}"));
            }
        }
        return errs;
    }

    public static bool TryParseOctet(string text, out byte octet)
    {
        octet = 0;
        if (string.IsNullOrEmpty(text) || text.Length > 3) return false;
        if (text.Length > 1 && text[0] == '0') return false;
        if (!text.All(char.IsAsciiDigit)) return false;
        if (!int.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out var val) || val > 255)
            return false;
        octet = (byte)val;
        return true;
    }

    public static bool TryComposeOctets(IReadOnlyList<string> octets, out string dotted, out uint hostOrder)
    {
        dotted = "";
        hostOrder = 0;
        if (octets.Count != 4) return false;
        uint acc = 0;
        var parts = new string[4];
        for (int i = 0; i < 4; i++)
        {
            var trimmed = octets[i]?.Trim() ?? "";
            if (!TryParseOctet(trimmed, out var b)) return false;
            acc = (acc << 8) | b;
            parts[i] = b.ToString(CultureInfo.InvariantCulture);
        }
        dotted = string.Join(".", parts);
        hostOrder = acc;
        return true;
    }

    public static bool TryParseIpv4(string text, out uint hostOrder)
    {
        hostOrder = 0;
        if (string.IsNullOrEmpty(text) || text.Length > 15) return false;
        var parts = text.Split('.');
        if (parts.Length != 4) return false;
        return TryComposeOctets(parts, out _, out hostOrder);
    }

    public static string[] SplitOctets(string dotted)
    {
        var p = (dotted ?? "").Split('.');
        return p.Length == 4 ? [p[0], p[1], p[2], p[3]] : ["0", "0", "0", "0"];
    }

    public static bool IsContiguousSubnetMask(uint maskHostOrder, out int prefixLen)
    {
        prefixLen = 0;
        if (maskHostOrder == 0u || maskHostOrder > 0xFFFFFFFCu) return false;
        uint inv = ~maskHostOrder;
        if ((inv & (inv + 1u)) != 0u) return false;
        uint tmp = maskHostOrder;
        int ones = 0;
        while ((tmp & 0x80000000u) != 0u)
        {
            ones++;
            tmp <<= 1;
        }
        prefixLen = ones;
        return ones is >= 1 and <= 30;
    }

    public static IReadOnlyList<SystemValidationError> ValidateNetworkDraft(
        string nicId,
        string addressType,
        IReadOnlyList<string> ipOctets,
        IReadOnlyList<string> maskOctets,
        IReadOnlyList<string> gwOctets,
        IReadOnlyList<string> dnsOctets,
        out ServiceHmiDraftValues? parsed,
        out IReadOnlyList<string> collidingRoles)
    {
        parsed = null;
        var errs = new List<SystemValidationError>();
        var colliding = new List<string>();

        if (nicId != "nic_hmi")
            errs.Add(new("nic_id", "NIC role locked; EtherCAT/Scanner/Spare cannot be rebound to Service-HMI"));

        if (addressType is not ("FIXED" or "DHCP"))
        {
            errs.Add(new("address_type", "Address type must be FIXED or DHCP (Real-time IP unsupported)"));
            collidingRoles = colliding;
            return errs;
        }

        var dnsOk = TryComposeOctets(dnsOctets, out var dnsStr, out var dnsVal);
        if (!dnsOk)
            errs.Add(new("dns", "DNS Server octets must be integers 0..255 (0.0.0.0 admissible)"));
        else if (dnsVal != 0u && (((dnsVal >> 24) == 127u) || ((dnsVal >> 24) >= 224u)))
            errs.Add(new("dns", "DNS Server cannot use loopback (127.x.x.x) or multicast/reserved range"));

        if (addressType == "DHCP")
        {
            var ipFallback = TryComposeOctets(ipOctets, out var ipFb, out _) ? ipFb : "192.168.50.10";
            var maskFallback = TryComposeOctets(maskOctets, out var maskFb, out _) ? maskFb : "255.255.255.0";
            var gwFallback = TryComposeOctets(gwOctets, out var gwFb, out _) ? gwFb : "0.0.0.0";
            collidingRoles = colliding;
            if (errs.Count == 0)
            {
                parsed = new ServiceHmiDraftValues(nicId, "DHCP", ipFallback, maskFallback, gwFallback, dnsStr);
            }
            return errs;
        }

        var ipOk = TryComposeOctets(ipOctets, out var ipStr, out var ipVal);
        if (!ipOk)
            errs.Add(new("ip", "IP address octets must be valid integers 0..255 (no silent clamping)"));
        else if (ipVal == 0u || ((ipVal >> 24) >= 224u))
            errs.Add(new("ip", "IP address cannot be 0.0.0.0 or multicast/broadcast (>= 224.0.0.0)"));

        var maskOk = TryComposeOctets(maskOctets, out var maskStr, out var maskVal);
        var maskContiguous = maskOk && IsContiguousSubnetMask(maskVal, out _);
        if (!maskOk)
            errs.Add(new("subnet_mask", "Subnet mask octets must be valid integers 0..255"));
        else if (!maskContiguous)
            errs.Add(new("subnet_mask", $"Non-contiguous subnet mask {maskStr} violates KSS 8.3 §6.1.6 leading-ones rule"));

        if (ipOk && ipVal != 0u)
        {
            foreach (var r in ReservedSubnets)
            {
                uint commonMask = maskContiguous ? (maskVal & r.MaskHost) : r.MaskHost;
                if ((ipVal & commonMask) == (r.NetHost & commonMask))
                {
                    if (!colliding.Contains(r.Id)) colliding.Add(r.Id);
                    errs.Add(new("ip", $"Subnet collision: {ipStr} overlaps locked {r.Role} ({r.Cidr})"));
                }
            }
        }

        if (ipOk && ipVal != 0u && maskContiguous)
        {
            uint hostPart = ipVal & (~maskVal);
            if (hostPart == 0u || hostPart == (~maskVal))
                errs.Add(new("ip", "IP address cannot be subnet network or broadcast address"));
        }

        var gwOk = TryComposeOctets(gwOctets, out var gwStr, out var gwVal);
        if (!gwOk)
            errs.Add(new("gateway", "Standard gateway octets must be valid integers 0..255 (0.0.0.0 admissible)"));
        else if (gwVal != 0u)
        {
            if (((gwVal >> 24) == 127u) || ((gwVal >> 24) >= 224u))
                errs.Add(new("gateway", "Standard gateway cannot use loopback or multicast/reserved range"));
            else if (ipOk && maskContiguous)
            {
                uint gwHost = gwVal & (~maskVal);
                if ((gwVal & maskVal) != (ipVal & maskVal) || gwVal == ipVal || gwHost == 0u || gwHost == (~maskVal))
                    errs.Add(new("gateway", "Non-zero gateway must be a distinct host on the Service-HMI subnet"));
            }
        }

        collidingRoles = colliding;
        if (errs.Count == 0)
        {
            parsed = new ServiceHmiDraftValues(nicId, "FIXED", ipStr, maskStr, gwStr, dnsStr);
        }
        return errs;
    }
}
