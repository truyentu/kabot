using RobotController.UI.Hmi.AutExt;

namespace RobotController.Tests.Hmi.AutExt;

public class AutExtValidationTests
{
    [Fact]
    public void DefaultPolicy_IsValid_AndPreservesShippingMoveEnable1025WithChckMovenaTrue()
    {
        var def = AutExtPolicyRecord.Default;
        Assert.Equal(1, def.PgnoType);
        Assert.Equal(8, def.PgnoLength);
        Assert.Equal(1025, def.MoveEnableInput);
        Assert.True(def.ChckMovena);

        var res = AutExtValidation.ValidatePolicy(def);
        Assert.True(res.IsValid);
        Assert.Equal("", res.Error);
    }

    [Theory]
    [InlineData(2, 6, "pgno_length", "BCD")]
    [InlineData(0, 8, "pgno_type", "PGNO_TYPE")]
    [InlineData(1, 17, "pgno_length", "1..16")]
    public void InvalidPgnoTypeOrBcdWidth_IsRejectedDeterministically(
        int pgnoType, int pgnoLen, string expectedField, string expectedFragment)
    {
        var p = AutExtPolicyRecord.Default with { PgnoType = pgnoType, PgnoLength = pgnoLen };
        var res = AutExtValidation.ValidatePolicy(p);
        Assert.False(res.IsValid);
        Assert.Equal(expectedField, res.Field);
        Assert.Contains(expectedFragment, res.Error, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void ConstantInputs1025And1026_BlockBitWindowOverlapAndEdgeInputs()
    {
        // PGNO bit window overlapping $IN[1025..1026]
        var overlap = AutExtPolicyRecord.Default with { PgnoFbit = 1020, PgnoLength = 8 };
        var r1 = AutExtValidation.ValidatePolicy(overlap);
        Assert.False(r1.IsValid);
        Assert.Equal("pgno_fbit", r1.Field);

        // Edge-triggered $EXT_START cannot be constant $IN[1025]
        var ext1025 = AutExtPolicyRecord.Default with { ExtStartInput = 1025 };
        var r2 = AutExtValidation.ValidatePolicy(ext1025);
        Assert.False(r2.IsValid);
        Assert.Equal("ext_start_input", r2.Field);

        // Parity channel overlapping PGNO bit window in Binary/BCD
        var parOverlap = AutExtPolicyRecord.Default with { PgnoFbit = 33, PgnoLength = 8, PgnoParity = -35 };
        var r3 = AutExtValidation.ValidatePolicy(parOverlap);
        Assert.False(r3.IsValid);
        Assert.Equal("pgno_parity", r3.Field);

        // P00.DAT 8-bit error start > 4089 exceeds $OUT[4096]
        var errOverflow = AutExtPolicyRecord.Default with { ErrToPlcFbit = 4092 };
        var r4 = AutExtValidation.ValidatePolicy(errOverflow);
        Assert.False(r4.IsValid);
        Assert.Equal("err_to_plc_fbit", r4.Field);

        // Immutable KSS 8.3 system input constants
        var empty = new Dictionary<int, bool>();
        Assert.True(AutExtValidation.GetSimInputBit(empty, 1025));
        Assert.False(AutExtValidation.GetSimInputBit(empty, 1026));
    }

    [Fact]
    public void DecodePgnoLocal_HandlesBinaryBcdParityAndOneOfNWithZeroMotion()
    {
        // 0b0010_0111 = 39 in Binary, 27 in BCD
        var bits = new Dictionary<int, bool>
        {
            [33] = true,
            [34] = true,
            [35] = true,
            [38] = true
        };

        var bin = AutExtValidation.DecodePgnoLocal(AutExtPolicyRecord.Default, bits);
        Assert.True(bin.Valid);
        Assert.Equal(39, bin.Pgno);
        Assert.False(bin.MotionDispatched);

        var bcd = AutExtValidation.DecodePgnoLocal(AutExtPolicyRecord.Default with { PgnoType = 2 }, bits);
        Assert.True(bcd.Valid);
        Assert.Equal(27, bcd.Pgno);

        // Invalid BCD nibble 0xA (bits 1 + 3 -> 10) -> code 1 PGNO_BCD_INVALID_DIGIT
        var invalidBcdBits = new Dictionary<int, bool> { [34] = true, [36] = true };
        var badBcd = AutExtValidation.DecodePgnoLocal(AutExtPolicyRecord.Default with { PgnoType = 2 }, invalidBcdBits);
        Assert.False(badBcd.Valid);
        Assert.True(badBcd.BcdDigitError);
        Assert.Equal(1, badBcd.P00ErrorByte);
        Assert.Equal("PGNO_BCD_INVALID_DIGIT", badBcd.ErrorCodeSym);

        // 1-of-n ignores parity and decodes single bit to 1-based program index
        var oneHotPolicy = AutExtPolicyRecord.Default with { PgnoType = 3, PgnoParity = -41 };
        var multiHot = AutExtValidation.DecodePgnoLocal(oneHotPolicy, bits);
        Assert.False(multiHot.Valid);
        Assert.True(multiHot.OneHotError);
        Assert.Equal(4, multiHot.P00ErrorByte);

        var singleHot = AutExtValidation.DecodePgnoLocal(oneHotPolicy, new Dictionary<int, bool> { [36] = true });
        Assert.True(singleHot.Valid);
        Assert.Equal(4, singleHot.Pgno);

        Assert.Contains("SWITCH PGNO", AutExtValidation.FormatCellSrcPreview(AutExtPolicyRecord.Default));
        Assert.Contains("ERR_FILE[64]", AutExtValidation.FormatP00DatPreview(AutExtPolicyRecord.Default));
    }
}
