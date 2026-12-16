//! FPU — Cortex-M4F 浮点单元（单精度为主 + 双精度骨架）
//!
//! Phase 4 实现：寄存器文件 S0-S31/D0-D15 别名、FPSCR 状态位、VFP 立即数展开、
//! 浮点运算语义（含异常标志 IOC/DZC/OFC/UFC/IXC）。
//!
//! 说明：
//! - 双精度运算仅作内部骨架；M4F 指令层拒绝 F64 计算，Dn 与 S(2n):S(2n+1) 别名。
//! - 单精度按精确结果与 RN 结果的关系实现 RN/RP/RM/RZ；双精度定向舍入仍为骨架实现。
//! - IXC（不精确）检测：单精度用 f64 精确中间量比对；双精度用 u128 尾数分解
//!   判断结果是否可无舍入表示（加法/减法/乘法精确可判，除法用整除性近似）。

/// FPU 寄存器文件（S0-S31 单精度 / D0-D15 双精度别名）
#[derive(Debug, Default, Clone)]
pub struct FpuRegisters {
    /// S0-S31 单精度寄存器（按位存储 u32）
    pub s: [u32; 32],
    /// FPSCR 浮点状态与控制寄存器
    pub fpscr: u32,
    /// FPCCR 浮点上下文控制（惰性压栈）
    pub fpccr: u32,
}

impl FpuRegisters {
    pub fn new() -> Self {
        Self::default()
    }

    /// 读取单精度寄存器 S[n]
    pub fn read_s(&self, n: usize) -> u32 {
        self.s[n & 0x1F]
    }

    /// 写入单精度寄存器 S[n]
    pub fn write_s(&mut self, n: usize, val: u32) {
        self.s[n & 0x1F] = val;
    }

    /// 读取双精度寄存器 D[n]（两个 S 寄存器组合）
    pub fn read_d(&self, n: usize) -> u64 {
        let idx = (n & 0xF) * 2;
        (self.s[idx] as u64) | ((self.s[idx + 1] as u64) << 32)
    }

    /// 写入双精度寄存器 D[n]
    pub fn write_d(&mut self, n: usize, val: u64) {
        let idx = (n & 0xF) * 2;
        self.s[idx] = val as u32;
        self.s[idx + 1] = (val >> 32) as u32;
    }

    /// 读取 FPSCR 标志位（N/Z/C/V）
    pub fn fpscr_flags(&self) -> (bool, bool, bool, bool) {
        (
            self.fpscr & (1 << 31) != 0, // N
            self.fpscr & (1 << 30) != 0, // Z
            self.fpscr & (1 << 29) != 0, // C
            self.fpscr & (1 << 28) != 0, // V
        )
    }

    /// 写入 N/Z/C/V 标志（VCMP 结果）
    pub fn set_nzcv(&mut self, n: bool, z: bool, c: bool, v: bool) {
        let mask = 0xF << 28;
        let val = ((n as u32) << 31) | ((z as u32) << 30) | ((c as u32) << 29) | ((v as u32) << 28);
        self.fpscr = (self.fpscr & !mask) | val;
    }

    /// 置位累积异常标志（IOC/DZC/OFC/UFC/IXC/IDC，均为粘性置位）
    pub fn set_cumulative(
        &mut self,
        ioc: bool,
        dzc: bool,
        ofc: bool,
        ufc: bool,
        ixc: bool,
        idc: bool,
    ) {
        let mut flags = 0u32;
        if ioc {
            flags |= 1 << 0;
        }
        if dzc {
            flags |= 1 << 1;
        }
        if ofc {
            flags |= 1 << 2;
        }
        if ufc {
            flags |= 1 << 3;
        }
        if ixc {
            flags |= 1 << 4;
        }
        if idc {
            flags |= 1 << 7;
        }
        self.fpscr |= flags;
    }

    /// 置位 QC（累积饱和标志，粘性）
    pub fn set_qc(&mut self) {
        self.fpscr |= 1 << 27;
    }

    /// 读取 QC 标志
    pub fn qc(&self) -> bool {
        self.fpscr & (1 << 27) != 0
    }

    /// 当前舍入模式（FPSCR[23:22]）
    pub fn rounding_mode(&self) -> FpRounding {
        match (self.fpscr >> 22) & 0x3 {
            0 => FpRounding::Nearest,
            1 => FpRounding::PlusInf,
            2 => FpRounding::MinusInf,
            _ => FpRounding::Zero,
        }
    }

    /// 刷新到零模式（FPSCR[24] FZ）
    pub fn flush_to_zero(&self) -> bool {
        self.fpscr & (1 << 24) != 0
    }

    /// 复位 FPU 状态
    pub fn reset(&mut self) {
        self.s = [0; 32];
        self.fpscr = 0;
    }
}

/// FPSCR 舍入模式
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FpRounding {
    /// 就近舍入（偶数，默认）
    Nearest,
    /// 向 +∞ 舍入
    PlusInf,
    /// 向 −∞ 舍入
    MinusInf,
    /// 向零舍入
    Zero,
}

/// VFP 立即数展开（ARM ARM VFPExpandImm，位模式匹配 QEMU vfp_expand_imm）
///
/// imm8 布局：bit7 = 符号，bit6 = 指数基选择（1 → 0x7C/0x3FE 基，0 → 0x80/0x400 基），
/// bit5:4 = 指数低 2 位，bit3:0 = 尾数高 4 位。
pub fn vfp_expand_imm(imm8: u8, double: bool) -> u64 {
    let sign = (imm8 & 0x80) as u64;
    let exp_base: u64 = if imm8 & 0x40 != 0 {
        if double {
            0x3FE
        } else {
            0x7C
        }
    } else {
        if double {
            0x400
        } else {
            0x80
        }
    };
    let exp = exp_base | (((imm8 >> 5) & 1) as u64) << 1 | (((imm8 >> 4) & 1) as u64);
    if double {
        (sign << 56) | (exp << 52) | (((imm8 & 0xF) as u64) << 48)
    } else {
        (sign << 24) | (exp << 23) | (((imm8 & 0xF) as u64) << 19)
    }
}

/// 单精度 f32 运算标志（供 exec 汇总到 FPSCR）
#[derive(Debug, Clone, Copy, Default)]
pub struct FpOpFlags {
    pub ioc: bool,
    pub dzc: bool,
    pub ofc: bool,
    pub ufc: bool,
    pub ixc: bool,
    pub idc: bool,
    /// 内部 f64 骨架保留的饱和标志；M4F VCVT 范围溢出使用 IOC。
    pub qc: bool,
}

impl FpOpFlags {
    fn probe_inputs_f64(&mut self, a: u64, b: u64) {
        self.idc = is_denormal_f64(a) || is_denormal_f64(b);
    }
}

/// 判断 f32 位模式是否为次正规数（指数域全 0 且尾数非 0）
pub fn is_denormal_f32(bits: u32) -> bool {
    bits & 0x7F80_0000 == 0 && bits & 0x007F_FFFF != 0
}

/// 判断 f64 位模式是否为次正规数
pub fn is_denormal_f64(bits: u64) -> bool {
    bits & 0x7FF0_0000_0000_0000 == 0 && bits & 0x000F_FFFF_FFFF_FFFF != 0
}

/// 判断 f32 是否为 NaN（安静或信号）
pub fn is_nan_f32(bits: u32) -> bool {
    bits & 0x7F80_0000 == 0x7F80_0000 && bits & 0x007F_FFFF != 0
}

/// 判断 f64 是否为 NaN
pub fn is_nan_f64(bits: u64) -> bool {
    bits & 0x7FF0_0000_0000_0000 == 0x7FF0_0000_0000_0000 && bits & 0x000F_FFFF_FFFF_FFFF != 0
}

/// 安静化 NaN（置尾数最高位）
pub fn quiet_nan(bits: u32) -> u32 {
    bits | 0x0040_0000
}

/// 判断 f32 是否为信号 NaN（尾数最高位为 0）
pub fn is_signaling_nan_f32(bits: u32) -> bool {
    is_nan_f32(bits) && bits & 0x0040_0000 == 0
}

/// 判断 f64 是否为信号 NaN
pub fn is_signaling_nan_f64(bits: u64) -> bool {
    is_nan_f64(bits) && bits & 0x0008_0000_0000_0000 == 0
}

/// 安静化 NaN（f64）
fn quiet_nan_f64(bits: u64) -> u64 {
    bits | 0x0008_0000_0000_0000
}

/// 默认 NaN（VSQRT 负数、DN=1 时使用）
pub const DEFAULT_NAN_F32: u32 = 0x7FC0_0000;
pub const DEFAULT_NAN_F64: u64 = 0x7FF8_0000_0000_0000;

/// NaN 传播：信号 NaN 优先并置 IOC；DN=1 时统一返回默认 NaN。
fn f32_nan_result(fpu: &FpuRegisters, values: &[u32]) -> Option<(u32, FpOpFlags)> {
    let mut flags = FpOpFlags::default();
    let mut selected = None;
    for &v in values {
        if is_signaling_nan_f32(v) {
            flags.ioc = true;
            selected = Some(v);
            break;
        }
        if selected.is_none() && is_nan_f32(v) {
            selected = Some(v);
        }
    }
    let nan = selected?;
    let res = if fpu.fpscr & (1 << 25) != 0 {
        DEFAULT_NAN_F32
    } else {
        quiet_nan(nan)
    };
    Some((res, flags))
}

/// 非融合乘加的加数 NaN 具有传播优先级；任一输入为信号 NaN 仍置 IOC。
fn f32_nonfused_nan_result(
    fpu: &FpuRegisters,
    addend: u32,
    a: u32,
    b: u32,
) -> Option<(u32, FpOpFlags)> {
    if !is_nan_f32(addend) {
        return f32_nan_result(fpu, &[a, b]);
    }
    let flags = FpOpFlags {
        ioc: [addend, a, b]
            .iter()
            .any(|&v| is_signaling_nan_f32(v)),
        ..Default::default()
    };
    let res = if fpu.fpscr & (1 << 25) != 0 {
        DEFAULT_NAN_F32
    } else {
        quiet_nan(addend)
    };
    Some((res, flags))
}

/// FZ 模式下将次正规输入当作有符号零，并记录 IDC。
pub(crate) fn f32_flush_input(fpu: &FpuRegisters, bits: u32, flags: &mut FpOpFlags) -> u32 {
    if fpu.flush_to_zero() && is_denormal_f32(bits) {
        flags.idc = true;
        bits & 0x8000_0000
    } else {
        bits
    }
}

/// 按「精确结果与 RN 结果的关系」做定向舍入。
fn round_f32_dir(mode: FpRounding, r: f32, rel: Ordering) -> f32 {
    match mode {
        FpRounding::Nearest => r,
        FpRounding::PlusInf => match rel {
            Ordering::Greater => next_up_f32(r),
            _ => r,
        },
        FpRounding::MinusInf => match rel {
            Ordering::Less => next_down_f32(r),
            _ => r,
        },
        FpRounding::Zero => match rel {
            Ordering::Greater if r.is_sign_negative() => next_up_f32(r),
            Ordering::Less if !r.is_sign_negative() => next_down_f32(r),
            _ => r,
        },
    }
}

/// 汇总舍入、溢出、下溢和 FZ 输出语义。
fn f32_finish(
    fpu: &FpuRegisters,
    wide: f64,
    rn: f32,
    rel: Ordering,
    mode: FpRounding,
    flags: &mut FpOpFlags,
) -> u32 {
    let res = round_f32_dir(mode, rn, rel);
    // OFC 取决于舍入后的指数：RN 已溢出，或定向舍入越过上界时才置位。
    let overflow = rn.is_infinite() || res.is_infinite();
    // f64 和式可能丢失最小正规数旁的微小残量；用精确关系补足舍入前微小判定。
    let tiny_at_normal_boundary = (rn == f32::MIN_POSITIVE && rel == Ordering::Less)
        || (rn == -f32::MIN_POSITIVE && rel == Ordering::Greater);
    let tiny = (wide != 0.0 && wide.abs() < f32::MIN_POSITIVE as f64)
        || tiny_at_normal_boundary;
    let inexact = rel != Ordering::Equal;
    if overflow {
        flags.ofc = true;
    }
    if overflow || inexact {
        flags.ixc = true;
    }
    if fpu.flush_to_zero() && tiny {
        // ARM FZ：输出刷成有符号零并置 UFC；此路径不另置 IXC。
        flags.ufc = true;
        flags.ixc = false;
        return res.to_bits() & 0x8000_0000;
    }
    if tiny && inexact {
        flags.ufc = true;
    }
    res.to_bits()
}

/// f32 除法中精确商与 RN 结果的关系。r×b 在 f64 中对 f32 输入精确。
fn f32_div_relation(a: f32, b: f32, r: f32) -> Ordering {
    if r == 0.0 {
        if a == 0.0 {
            return Ordering::Equal;
        }
        return if a.is_sign_negative() == b.is_sign_negative() {
            Ordering::Greater
        } else {
            Ordering::Less
        };
    }
    if r.is_infinite() {
        return if r.is_sign_positive() {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    let product = (r as f64) * (b as f64);
    let a64 = a as f64;
    if product == a64 {
        return Ordering::Equal;
    }
    let r_above_exact = if b.is_sign_positive() {
        product > a64
    } else {
        product < a64
    };
    if r_above_exact {
        Ordering::Less
    } else {
        Ordering::Greater
    }
}

/// f32 二元运算公共路径：NaN/无效运算 → FZ 输入 → 精确关系舍入与标志。
fn f32_binary(fpu: &FpuRegisters, a: u32, b: u32, op: BinOp) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let a = f32_flush_input(fpu, a, &mut flags);
    let b = f32_flush_input(fpu, b, &mut flags);
    if let Some((res, nan_flags)) = f32_nan_result(fpu, &[a, b]) {
        flags.ioc |= nan_flags.ioc;
        return (res, flags);
    }
    let ra = f32::from_bits(a);
    let rb = f32::from_bits(b);
    let invalid = match op {
        BinOp::Add => {
            ra.is_infinite()
                && rb.is_infinite()
                && ra.is_sign_negative() != rb.is_sign_negative()
        }
        BinOp::Sub => {
            ra.is_infinite()
                && rb.is_infinite()
                && ra.is_sign_negative() == rb.is_sign_negative()
        }
        BinOp::Mul => {
            (ra == 0.0 && rb.is_infinite()) || (rb == 0.0 && ra.is_infinite())
        }
        BinOp::Div => (ra == 0.0 && rb == 0.0) || (ra.is_infinite() && rb.is_infinite()),
    };
    if invalid {
        flags.ioc = true;
        return (DEFAULT_NAN_F32, flags);
    }
    if matches!(op, BinOp::Div) && rb == 0.0 && ra.is_finite() && ra != 0.0 {
        flags.dzc = true;
        return (0x7F80_0000 | ((a ^ b) & 0x8000_0000), flags);
    }
    let mut rn = match op {
        BinOp::Add => ra + rb,
        BinOp::Sub => ra - rb,
        BinOp::Mul => ra * rb,
        BinOp::Div => ra / rb,
    };
    // 剩余含 Inf 的形式均为精确结果（无效形式已在上面拦截）。
    if ra.is_infinite() || rb.is_infinite() {
        return (rn.to_bits(), flags);
    }
    let wide = match op {
        BinOp::Add => ra as f64 + rb as f64,
        BinOp::Sub => ra as f64 - rb as f64,
        BinOp::Mul => ra as f64 * rb as f64,
        BinOp::Div => ra as f64 / rb as f64,
    };
    if wide == 0.0
        && fpu.rounding_mode() == FpRounding::MinusInf
        && matches!(op, BinOp::Add | BinOp::Sub)
    {
        let effective_b_negative = rb.is_sign_negative() ^ matches!(op, BinOp::Sub);
        if ra != 0.0 || rb != 0.0 || ra.is_sign_negative() != effective_b_negative {
            rn = -0.0;
        }
    }
    let rel = match op {
        BinOp::Add => f64_add_relation(ra as f64, rb as f64, rn as f64),
        BinOp::Sub => f64_add_relation(ra as f64, -(rb as f64), rn as f64),
        BinOp::Mul => f64_mul_relation(ra as f64, rb as f64, rn as f64),
        BinOp::Div => f32_div_relation(ra, rb, rn),
    };
    let res = f32_finish(fpu, wide, rn, rel, fpu.rounding_mode(), &mut flags);
    (res, flags)
}

/// f32 加法（含 FPSCR 舍入模式与异常标志）
pub fn f32_add(fpu: &FpuRegisters, a: u32, b: u32) -> (u32, FpOpFlags) {
    f32_binary(fpu, a, b, BinOp::Add)
}

/// f32 减法
pub fn f32_sub(fpu: &FpuRegisters, a: u32, b: u32) -> (u32, FpOpFlags) {
    f32_binary(fpu, a, b, BinOp::Sub)
}

/// f32 乘法
pub fn f32_mul(fpu: &FpuRegisters, a: u32, b: u32) -> (u32, FpOpFlags) {
    f32_binary(fpu, a, b, BinOp::Mul)
}

/// f32 除法（除零 → DZC）
pub fn f32_div(fpu: &FpuRegisters, a: u32, b: u32) -> (u32, FpOpFlags) {
    f32_binary(fpu, a, b, BinOp::Div)
}

/// f32 平方根（NaN/DN、FZ 输入、IOC/IXC 与 FPSCR 舍入模式）
pub fn f32_sqrt(fpu: &FpuRegisters, bits: u32) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    if let Some(nan) = f32_nan_result(fpu, &[bits]) {
        return nan;
    }
    let bits = f32_flush_input(fpu, bits, &mut flags);
    let value = f32::from_bits(bits);
    if value < 0.0 {
        flags.ioc = true;
        return (DEFAULT_NAN_F32, flags);
    }
    if value == 0.0 || value.is_infinite() {
        return (bits, flags);
    }
    let rn = value.sqrt();
    let square = (rn as f64) * (rn as f64);
    let value64 = value as f64;
    let rel = if square == value64 {
        Ordering::Equal
    } else if square > value64 {
        Ordering::Less
    } else {
        Ordering::Greater
    };
    if rel != Ordering::Equal {
        flags.ixc = true;
    }
    let res = round_f32_dir(fpu.rounding_mode(), rn, rel);
    (res.to_bits(), flags)
}

/// 从 f64 按舍入模式取 f32（next_up/next_down 逐位调整）
fn round_f64_per_mode_f32(mode: FpRounding, v: f64) -> f32 {
    let rn = v as f32;
    let rel = if v.is_nan() {
        Ordering::Equal
    } else {
        v.partial_cmp(&(rn as f64)).unwrap_or(Ordering::Equal)
    };
    round_f32_dir(mode, rn, rel)
}

/// 下一个（向 +∞ 方向）可表示的 f32
fn next_up_f32(f: f32) -> f32 {
    if f.is_nan() || f == f32::INFINITY {
        return f;
    }
    if f == 0.0 {
        return f32::from_bits(1); // +最小次正规
    }
    if f.is_sign_negative() {
        f32::from_bits(f.to_bits() - 1)
    } else {
        f32::from_bits(f.to_bits() + 1)
    }
}

/// 下一个（向 −∞ 方向）可表示的 f32
fn next_down_f32(f: f32) -> f32 {
    if f.is_nan() || f == f32::NEG_INFINITY {
        return f;
    }
    if f == 0.0 {
        return f32::from_bits(0x8000_0001); // −最小次正规
    }
    if f.is_sign_negative() {
        f32::from_bits(f.to_bits() + 1)
    } else {
        f32::from_bits(f.to_bits() - 1)
    }
}

/// f32 融合乘加（VFMA/VFMS/VFNMA/VFNMS，单舍入）
pub fn f32_mul_add(
    fpu: &FpuRegisters,
    a: u32,
    b: u32,
    c: u32,
    neg_prod: bool,
    neg_acc: bool,
) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let a = f32_flush_input(fpu, a, &mut flags);
    let b = f32_flush_input(fpu, b, &mut flags);
    let c = f32_flush_input(fpu, c, &mut flags);
    // 融合乘积取反只改变第一乘数，第二乘数符号不变。
    let nan_a = if neg_prod ^ neg_acc { a ^ 0x8000_0000 } else { a };
    let nan_c = if neg_acc { c ^ 0x8000_0000 } else { c };
    let ra = f32::from_bits(a);
    let rb = f32::from_bits(b);
    let rc = f32::from_bits(c);
    // 加数 SNaN 优先传播；无效乘积优先于 QNaN 加数，但不能吞掉 SNaN。
    if is_signaling_nan_f32(nan_c) {
        flags.ioc = true;
        let res = if fpu.fpscr & (1 << 25) != 0 {
            DEFAULT_NAN_F32
        } else {
            quiet_nan(nan_c)
        };
        return (res, flags);
    }
    if (ra == 0.0 && rb.is_infinite()) || (rb == 0.0 && ra.is_infinite()) {
        flags.ioc = true;
        return (DEFAULT_NAN_F32, flags);
    }
    if let Some((res, nan_flags)) = f32_nan_result(fpu, &[nan_c, nan_a, b]) {
        flags.ioc |= nan_flags.ioc;
        return (res, flags);
    }
    let pa = if neg_prod { -ra } else { ra };
    let product_is_inf = pa.is_infinite() || rb.is_infinite();
    let product_negative = pa.is_sign_negative() ^ rb.is_sign_negative();
    if product_is_inf
        && rc.is_infinite()
        && product_negative != rc.is_sign_negative()
    {
        flags.ioc = true;
        return (DEFAULT_NAN_F32, flags);
    }
    let rc_is_inf = rc.is_infinite();
    // 取反形式等价于对乘积和加数同时取反后再做融合运算；
    // 这样精确零的符号也遵循当前舍入模式，而不是机械翻转 RN 的 +0。
    let (pa, rc) = if neg_acc { (-pa, -rc) } else { (pa, rc) };
    let mut rn = pa.mul_add(rb, rc);
    if product_is_inf || rc_is_inf {
        return (rn.to_bits(), flags);
    }
    // f32 乘积在 f64 中精确；再用精确加法关系判定融合结果的舍入方向。
    let product = (pa as f64) * (rb as f64);
    let wide = product + rc as f64;
    if wide == 0.0
        && fpu.rounding_mode() == FpRounding::MinusInf
        && (product != 0.0
            || rc != 0.0
            || product.is_sign_negative() != rc.is_sign_negative())
    {
        rn = -0.0;
    }
    let rel = f64_add_relation(product, rc as f64, rn as f64);
    let res = f32_finish(fpu, wide, rn, rel, fpu.rounding_mode(), &mut flags);
    (res, flags)
}

/// f32 非融合乘加（VMLA/VMLS/VNMLA/VNMLS）：乘法与加法各舍入一次，
/// 中间乘积的 UFC/IXC 等异常必须保留，即使最终和已回到正规数范围。
pub fn f32_mul_add_nonfused(
    fpu: &FpuRegisters,
    a: u32,
    b: u32,
    c: u32,
    neg_prod: bool,
    neg_acc: bool,
) -> (u32, FpOpFlags) {
    // 先按原乘数舍入乘积，再翻转乘积符号；即使最终传播 NaN，也保留乘积异常。
    let product_negated = neg_prod ^ neg_acc;
    let c = if neg_acc { c ^ 0x8000_0000 } else { c };
    let (product, mut flags) = f32_mul(fpu, a, b);
    let product = if product_negated {
        product ^ 0x8000_0000
    } else {
        product
    };
    let c = f32_flush_input(fpu, c, &mut flags);
    // 非融合乘积的取反作用于乘积结果，因此两个乘数的传播 NaN 都随乘积翻符号。
    let nan_a = if product_negated { a ^ 0x8000_0000 } else { a };
    let nan_b = if product_negated { b ^ 0x8000_0000 } else { b };
    if let Some((res, nan_flags)) = f32_nonfused_nan_result(fpu, c, nan_a, nan_b) {
        flags.ioc |= nan_flags.ioc;
        return (res, flags);
    }
    let (res, add_flags) = f32_add(fpu, c, product);
    flags.ioc |= add_flags.ioc;
    flags.dzc |= add_flags.dzc;
    flags.ofc |= add_flags.ofc;
    flags.ufc |= add_flags.ufc;
    flags.ixc |= add_flags.ixc;
    flags.idc |= add_flags.idc;
    flags.qc |= add_flags.qc;
    (res, flags)
}

// ==================== 双精度（骨架） ====================

/// f64 加法
pub fn f64_add(fpu: &FpuRegisters, a: u64, b: u64) -> (u64, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    flags.probe_inputs_f64(a, b);
    if is_nan_f64(a) || is_nan_f64(b) {
        flags.ioc = true;
        let nan = if is_nan_f64(a) { a } else { b };
        return (quiet_nan_f64(nan), flags);
    }
    let ra = f64::from_bits(a);
    let rb = f64::from_bits(b);
    let res = ra + rb;
    let mode = fpu.rounding_mode();
    if mode == FpRounding::Nearest {
        f64_common_flags(ra, rb, res, &mut flags, BinOp::Add);
        (res.to_bits(), flags)
    } else {
        let rel = f64_add_relation(ra, rb, res);
        let final_res = round_f64_dir(mode, res, rel);
        f64_dir_flags(ra, rb, final_res, rel, &mut flags);
        (final_res.to_bits(), flags)
    }
}

/// f64 减法
pub fn f64_sub(fpu: &FpuRegisters, a: u64, b: u64) -> (u64, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    flags.probe_inputs_f64(a, b);
    if is_nan_f64(a) || is_nan_f64(b) {
        flags.ioc = true;
        let nan = if is_nan_f64(a) { a } else { b };
        return (quiet_nan_f64(nan), flags);
    }
    let ra = f64::from_bits(a);
    let rb = f64::from_bits(b);
    let res = ra - rb;
    let mode = fpu.rounding_mode();
    if mode == FpRounding::Nearest {
        f64_common_flags(ra, rb, res, &mut flags, BinOp::Sub);
        (res.to_bits(), flags)
    } else {
        let rel = f64_add_relation(ra, -rb, res);
        let final_res = round_f64_dir(mode, res, rel);
        f64_dir_flags(ra, rb, final_res, rel, &mut flags);
        (final_res.to_bits(), flags)
    }
}

/// f64 乘法
pub fn f64_mul(fpu: &FpuRegisters, a: u64, b: u64) -> (u64, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    flags.probe_inputs_f64(a, b);
    if is_nan_f64(a) || is_nan_f64(b) {
        flags.ioc = true;
        let nan = if is_nan_f64(a) { a } else { b };
        return (quiet_nan_f64(nan), flags);
    }
    let ra = f64::from_bits(a);
    let rb = f64::from_bits(b);
    let res = ra * rb;
    let mode = fpu.rounding_mode();
    if mode == FpRounding::Nearest {
        f64_common_flags(ra, rb, res, &mut flags, BinOp::Mul);
        (res.to_bits(), flags)
    } else {
        let rel = f64_mul_relation(ra, rb, res);
        let final_res = round_f64_dir(mode, res, rel);
        f64_dir_flags(ra, rb, final_res, rel, &mut flags);
        (final_res.to_bits(), flags)
    }
}

/// f64 除法
pub fn f64_div(fpu: &FpuRegisters, a: u64, b: u64) -> (u64, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    flags.probe_inputs_f64(a, b);
    if is_nan_f64(a) || is_nan_f64(b) {
        flags.ioc = true;
        let nan = if is_nan_f64(a) { a } else { b };
        return (quiet_nan_f64(nan), flags);
    }
    let ra = f64::from_bits(a);
    let rb = f64::from_bits(b);
    if rb == 0.0 && ra != 0.0 {
        flags.dzc = true;
        let res = if ra > 0.0 {
            f64::INFINITY
        } else {
            f64::NEG_INFINITY
        };
        return (res.to_bits(), flags);
    }
    let res = ra / rb;
    let mode = fpu.rounding_mode();
    if mode == FpRounding::Nearest {
        f64_common_flags(ra, rb, res, &mut flags, BinOp::Div);
        (res.to_bits(), flags)
    } else {
        let rel = f64_div_relation(ra, rb, res);
        let final_res = round_f64_dir(mode, res, rel);
        f64_dir_flags(ra, rb, final_res, rel, &mut flags);
        (final_res.to_bits(), flags)
    }
}

/// f64 乘加（融合单舍入）
pub fn f64_mul_add(
    _fpu: &FpuRegisters,
    a: u64,
    b: u64,
    c: u64,
    neg_prod: bool,
    neg_acc: bool,
) -> (u64, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    flags.probe_inputs_f64(a, b);
    flags.probe_inputs_f64(c, 0);
    let ra = f64::from_bits(a);
    let rb = f64::from_bits(b);
    let rc = f64::from_bits(c);
    if is_nan_f64(a) || is_nan_f64(b) || is_nan_f64(c) {
        flags.ioc = true;
        let nan = if is_nan_f64(a) {
            a
        } else if is_nan_f64(b) {
            b
        } else {
            c
        };
        return (quiet_nan_f64(nan), flags);
    }
    let (pa, pb) = if neg_prod { (-ra, rb) } else { (ra, rb) };
    let res = pa.mul_add(pb, rc);
    let res = if neg_acc { -res } else { res };
    if res.is_infinite() && !ra.is_infinite() && !rb.is_infinite() && !rc.is_infinite() {
        flags.ofc = true;
        flags.ixc = true;
    }
    if is_denormal_f64(res.to_bits()) {
        flags.ufc = true;
        flags.ixc = true;
    }
    (res.to_bits(), flags)
}

#[derive(Clone, Copy)]
enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
}

/// 汇总 f64 二元运算通用标志（含精确性判定）
fn f64_common_flags(a: f64, b: f64, res: f64, flags: &mut FpOpFlags, op: BinOp) {
    if res.is_infinite() && !a.is_infinite() && !b.is_infinite() {
        flags.ofc = true;
        flags.ixc = true;
    }
    if is_denormal_f64(res.to_bits()) {
        flags.ufc = true;
        flags.ixc = true;
    }
    // 精确性判定：u128 尾数分解（加法/减法/乘法精确可判；除法用整除性近似）
    let exact = match op {
        BinOp::Add => f64_add_exact(a, b),
        BinOp::Sub => f64_add_exact(a, -b),
        BinOp::Mul => f64_mul_exact(a, b),
        BinOp::Div => f64_div_exact(a, b),
    };
    if !exact {
        flags.ixc = true;
    }
}

/// 分解 f64 为 (尾数, 无偏指数)；零与次正规按 ARM 语义简化处理
fn f64_decompose(v: f64) -> (u64, i32) {
    let bits = v.to_bits();
    let exp = ((bits >> 52) & 0x7FF) as i32;
    let frac = bits & 0xF_FFFF_FFFF_FFFF;
    if exp == 0 {
        // 次正规/零：尾数无隐含位
        (frac, -1022)
    } else {
        (frac | (1 << 52), exp - 1023)
    }
}

/// f64 加法/减法精确性：结果可无舍入表示（u128 尾数算术）
fn f64_add_exact(a: f64, b: f64) -> bool {
    if a == 0.0 || b == 0.0 {
        return true;
    }
    if a.is_infinite() || b.is_infinite() {
        return true; // 无穷结果由 OFC 处理，不算舍入
    }
    let (ma, ea) = f64_decompose(a);
    let (mb, eb) = f64_decompose(b);
    // 统一到较大指数
    let (big_m, big_e, small_m, small_e) = if ea >= eb {
        (ma, ea, mb, eb)
    } else {
        (mb, eb, ma, ea)
    };
    let diff = (big_e - small_e) as u32;
    if diff > 52 {
        // 小操作数完全落在目标 LSB 之下 → 结果需要舍入（除非被吸收为 0）
        return false;
    }
    // 尾数符号：以 f64 符号分离处理
    let sign_a = a.is_sign_negative();
    let sign_b = b.is_sign_negative();
    // 对齐：小尾数右移 diff，移出位记 sticky
    let shifted = if diff >= 64 {
        (0u128, small_m != 0)
    } else {
        let sm = small_m as u128;
        (sm >> diff, (sm & ((1u128 << diff) - 1)) != 0)
    };
    if shifted.1 {
        return false; // 移出非零位 → 必然舍入
    }
    let (mut m_big, mut m_small) = (big_m as u128, shifted.0);
    if sign_a != (ea >= eb) {
        m_big = m_big.wrapping_neg();
    }
    if sign_b != (ea < eb) {
        m_small = m_small.wrapping_neg();
    }
    let sum = m_big.wrapping_add(m_small);
    // 归一化后有效位数 ≤ 53 且无被移出的非零位 → 精确
    sig_bits_u128(sum) <= 53
}

/// f64 乘法精确性：尾数乘积的有效位数 ≤ 53
fn f64_mul_exact(a: f64, b: f64) -> bool {
    if a == 0.0 || b == 0.0 {
        return true;
    }
    if a.is_infinite() || b.is_infinite() {
        return true;
    }
    let (ma, _ea) = f64_decompose(a);
    let (mb, _eb) = f64_decompose(b);
    let p = (ma as u128) * (mb as u128);
    if p == 0 {
        return true;
    }
    sig_bits_u128(p) <= 53
}

/// f64 除法精确性近似：约分后分母为 2 的幂且商有效位数 ≤ 53
fn f64_div_exact(a: f64, b: f64) -> bool {
    if a == 0.0 {
        return true;
    }
    if b.is_infinite() || a.is_infinite() {
        return true;
    }
    let (ma, ea) = f64_decompose(a);
    let (mb, eb) = f64_decompose(b);
    let g = gcd_u64(ma, mb);
    let m1 = ma / g;
    let m2 = mb / g;
    if !m2.is_power_of_two() {
        return false; // 分母含奇因子 → 二进制无限循环 → 不精确
    }
    let shift = m2.trailing_zeros();
    // 商 = m1 × 2^(ea - eb - shift)：需归一化后有效位数 ≤ 53
    let sig = sig_bits_u64(m1);
    if sig > 53 {
        return false;
    }
    // 指数范围检查（正规结果可表示性；次正规除法近似认为不精确）
    let exp = ea - eb - shift as i32;
    (-1021..=1024).contains(&exp)
}

/// 有效位数（bit_length − 尾随零），0 返回 0
fn sig_bits_u128(x: u128) -> usize {
    if x == 0 {
        0
    } else {
        (128 - x.leading_zeros() - x.trailing_zeros()) as usize
    }
}

/// 有效位数（u64）
fn sig_bits_u64(x: u64) -> usize {
    if x == 0 {
        0
    } else {
        (64 - x.leading_zeros() - x.trailing_zeros()) as usize
    }
}

fn gcd_u64(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = b;
        b = a % b;
        a = t;
    }
    a
}

// ==================== f64 定向舍入（P5-补：RZ/RP/RM 精确化） ====================
//
// 策略：以原生 f64 运算得到正确舍入的 RN 结果 r，再按「精确结果与 r 的大小关系」
// 用 next_up/next_down 调整 1 ulp 得到 RZ/RP/RM 结果。
// - 加/减/乘：精确结果用 u128/i128 尾数算术精确求出，关系判定精确（含 sticky 尾）。
// - 除：RN 结果正确舍入；关系用融合乘加余数 r*b-a 的符号近似判定（常规值可靠，
//   极端指数差场景有理论误差，见 f64_div_relation 注释）。

use std::cmp::Ordering;

/// 下一个可表示的 f64（向 +∞）
fn next_up_f64(f: f64) -> f64 {
    if f.is_nan() || f == f64::INFINITY {
        return f;
    }
    if f == 0.0 {
        return f64::from_bits(1); // +最小次正规
    }
    if f.is_sign_negative() {
        f64::from_bits(f.to_bits() - 1)
    } else {
        f64::from_bits(f.to_bits() + 1)
    }
}

/// 下一个可表示的 f64（向 −∞）
fn next_down_f64(f: f64) -> f64 {
    if f.is_nan() || f == f64::NEG_INFINITY {
        return f;
    }
    if f == 0.0 {
        return f64::from_bits(0x8000_0000_0000_0001); // −最小次正规
    }
    if f.is_sign_negative() {
        f64::from_bits(f.to_bits() + 1)
    } else {
        f64::from_bits(f.to_bits() - 1)
    }
}

/// 按舍入模式对 RN 结果 r 做定向调整（rel = 精确结果与 r 的关系）
fn round_f64_dir(mode: FpRounding, r: f64, rel: Ordering) -> f64 {
    match mode {
        FpRounding::Nearest => r,
        FpRounding::Zero => match rel {
            Ordering::Equal => r,
            Ordering::Greater => {
                if r > 0.0 {
                    r
                } else {
                    next_up_f64(r)
                }
            }
            Ordering::Less => {
                if r > 0.0 {
                    next_down_f64(r)
                } else {
                    r
                }
            }
        },
        FpRounding::PlusInf => match rel {
            Ordering::Equal => r,
            Ordering::Greater => next_up_f64(r),
            Ordering::Less => r,
        },
        FpRounding::MinusInf => match rel {
            Ordering::Equal => r,
            Ordering::Greater => r,
            Ordering::Less => next_down_f64(r),
        },
    }
}

/// 定向舍入路径的通用标志（OFC/UFC/IXC）
fn f64_dir_flags(a: f64, b: f64, res: f64, rel: Ordering, flags: &mut FpOpFlags) {
    if res.is_infinite() && !a.is_infinite() && !b.is_infinite() {
        flags.ofc = true;
        flags.ixc = true;
    }
    if is_denormal_f64(res.to_bits()) {
        flags.ufc = true;
        flags.ixc = true;
    }
    if rel != Ordering::Equal {
        flags.ixc = true;
    }
}

/// 精确加法结果：返回 (有符号尾数 i128, 指数, 尾整数 u64, 尾指数, 尾为负)
/// 值 = sig × 2^(exp-52) ± tail_int × 2^(tail_exp-52)，|tail_int × 2^(tail_exp-exp)| < 1 帧 LSB
fn f64_exact_add(a: f64, b: f64) -> (i128, i32, u64, i32, bool) {
    let sa = a.is_sign_negative();
    let sb = b.is_sign_negative();
    let (ma, ea) = f64_decompose(a);
    let (mb, eb) = f64_decompose(b);
    let (big_m, big_e, small_m, small_e, big_neg, small_neg) = if ea >= eb {
        (ma, ea, mb, eb, sa, sb)
    } else {
        (mb, eb, ma, ea, sb, sa)
    };
    let diff = (big_e - small_e) as u32;
    let (shifted, tail_int) = if diff >= 64 {
        (0i128, small_m)
    } else {
        let sm = small_m as i128;
        (sm >> diff, small_m & ((1u64 << diff) - 1))
    };
    let mut sig = big_m as i128;
    if big_neg {
        sig = -sig;
    }
    let mut s = shifted;
    if small_neg {
        s = -s;
    }
    (sig + s, big_e, tail_int, small_e, small_neg)
}

/// 精确结果 (sig, exp, tail_int, tail_exp, tail_neg) 与 RN 结果 r 的比较。
///
/// 将三者统一到公共指数帧（min(exp, rexp)）做有符号 i128 全精度比较；
/// 尾数右移丢失的位以 sticky 破平。RN 语义下指数差 ≤ 1，60 位移位余量充足，
/// 超出时（非法数据防御）结果可能不准（见 f64_div_relation 的近似注记）。
fn cmp_exact_vs_f64(
    sig: i128,
    exp: i32,
    tail_int: u64,
    tail_exp: i32,
    tail_neg: bool,
    r: f64,
) -> Ordering {
    if r == 0.0 {
        if sig != 0 || tail_int != 0 {
            let neg = sig < 0 || (sig == 0 && tail_neg);
            return if neg {
                Ordering::Less
            } else {
                Ordering::Greater
            };
        }
        return Ordering::Equal;
    }
    if r.is_infinite() {
        return if r > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    let (rsig, rexp) = f64_decompose(r);
    let e_min = exp.min(rexp);
    // sig / rsig 左移到公共帧（带符号；r 的符号并入 rsig）
    let lhs = (sig as i128) << (exp - e_min).min(60);
    let r_signed = if r.is_sign_negative() {
        -(rsig as i128)
    } else {
        rsig as i128
    };
    let rhs = r_signed << (rexp - e_min).min(60);
    // tail 对齐：tail_exp ≤ exp；可能需右移（丢失位 → sticky）
    let (tail_v, tail_sticky) = if tail_exp >= e_min {
        ((tail_int as i128) << (tail_exp - e_min).min(60), false)
    } else {
        let sh = (e_min - tail_exp).min(64);
        if sh >= 64 {
            (0i128, tail_int != 0)
        } else {
            (
                (tail_int as i128) >> sh,
                (tail_int & ((1u64 << sh) - 1)) != 0,
            )
        }
    };
    let tail_signed = if tail_neg { -tail_v } else { tail_v };
    let diff = lhs + tail_signed - rhs;
    match diff.cmp(&0) {
        Ordering::Equal => {
            // 帧内整数相等：由 sticky 破平
            if tail_sticky {
                if tail_neg {
                    Ordering::Less
                } else {
                    Ordering::Greater
                }
            } else {
                Ordering::Equal
            }
        }
        o => o,
    }
}

/// 加法/减法：精确结果与 RN 结果 r 的关系
fn f64_add_relation(a: f64, b: f64, r: f64) -> Ordering {
    if a == 0.0 || b == 0.0 {
        // 精确结果 = 另一操作数
        let x = if a == 0.0 { b } else { a };
        return if x < r {
            Ordering::Less
        } else if x > r {
            Ordering::Greater
        } else {
            Ordering::Equal
        };
    }
    if r.is_infinite() {
        // 精确有限 → 与 ±Inf 的关系
        return if r > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    let (sig, exp, tail_int, tail_exp, tail_neg) = f64_exact_add(a, b);
    cmp_exact_vs_f64(sig, exp, tail_int, tail_exp, tail_neg, r)
}

/// 乘法：精确乘积（u128 尾数，无尾数）与 RN 结果 r 的关系
fn f64_mul_relation(a: f64, b: f64, r: f64) -> Ordering {
    if a == 0.0 || b == 0.0 {
        // 精确结果 = ±0
        return if r == 0.0 {
            Ordering::Equal
        } else if r > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    if r.is_infinite() {
        return if r > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    let (ma, ea) = f64_decompose(a);
    let (mb, eb) = f64_decompose(b);
    let mut sig = (ma as i128) * (mb as i128);
    if a.is_sign_negative() ^ b.is_sign_negative() {
        sig = -sig;
    }
    // 两个 53 位尾数相乘后，值 = sig × 2^(ea+eb-104)；
    // cmp_exact_vs_f64 的指数帧为 exp-52，因此这里须再减 52。
    cmp_exact_vs_f64(sig, ea + eb - 52, 0, ea + eb - 52, false, r)
}

/// 除法：关系近似判定（余数符号法）。
///
/// rem = fma(r, b, -a) = r×b − a（单舍入）。rem 的符号给出 r 相对 a/b 的偏向：
/// r×b > a ⟺ r > a/b（b > 0 时）。常规指数范围内可靠；极端指数差场景（次正规/超大
/// 指数）fma 自身舍入可能引入误差，属近似（与 f32 除法的既有近似同级别）。
fn f64_div_relation(a: f64, b: f64, r: f64) -> Ordering {
    if r == 0.0 {
        if a == 0.0 {
            return Ordering::Equal; // 0/b = 0
        }
        return if (a > 0.0) == (b > 0.0) {
            Ordering::Greater
        } else {
            Ordering::Less
        };
    }
    if r.is_infinite() {
        return if r > 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    let rem = r.mul_add(b, -a); // r×b − a（融合单舍入）
    if rem == 0.0 {
        Ordering::Equal
    } else if (rem > 0.0) == (b > 0.0) {
        Ordering::Less // r > a/b → 精确 < r
    } else {
        Ordering::Greater
    }
}

// ==================== VCVT 转换（整数 ↔ 浮点） ====================

/// 整数 → f32（按 FPSCR 舍入模式；整数在 f64 中精确，无双重舍入）
pub fn cvt_int_to_f32(fpu: &FpuRegisters, x: i64) -> (f32, FpOpFlags) {
    let res = round_f64_per_mode_f32(fpu.rounding_mode(), x as f64);
    let flags = FpOpFlags {
        ixc: res as f64 != x as f64,
        ..Default::default()
    };
    (res, flags)
}

/// 整数 → f64（i32/u32 在 f64 中精确）
pub fn cvt_int_to_f64(x: i64) -> f64 {
    x as f64
}

/// f32 → 有符号/无符号 32 位整数
///
/// `round_nearest`：true = VCVTR（按 FPSCR.RMode 舍入），false = VCVT（朝零舍入）。
/// 语义：NaN → 0 + IOC；越界 → 饱和 + IOC；舍入发生 → IXC。
pub fn cvt_f32_to_int(
    fpu: &FpuRegisters,
    bits: u32,
    signed: bool,
    round_nearest: bool,
) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let bits = f32_flush_input(fpu, bits, &mut flags);
    let f = f32::from_bits(bits);
    if f.is_nan() {
        flags.ioc = true;
        return (0, flags);
    }
    let fv = f as f64;
    let rounded = if round_nearest {
        (match fpu.rounding_mode() {
            FpRounding::Nearest => f.round_ties_even(),
            FpRounding::PlusInf => f.ceil(),
            FpRounding::MinusInf => f.floor(),
            FpRounding::Zero => f.trunc(),
        }) as f64
    } else {
        f.trunc() as f64
    };
    if signed {
        if rounded > 2147483647.0 {
            flags.ioc = true;
            return (0x7FFF_FFFF, flags);
        }
        if rounded < -2147483648.0 {
            flags.ioc = true;
            return (0x8000_0000, flags);
        }
        if rounded != fv {
            flags.ixc = true;
        }
        (rounded as i64 as u32, flags)
    } else {
        if rounded > 4294967295.0 {
            flags.ioc = true;
            return (0xFFFF_FFFF, flags);
        }
        if rounded < 0.0 {
            flags.ioc = true;
            return (0, flags);
        }
        if rounded != fv {
            flags.ixc = true;
        }
        (rounded as u64 as u32, flags)
    }
}

/// f64 → 有符号/无符号 32 位整数
pub fn cvt_f64_to_int(
    _fpu: &FpuRegisters,
    bits: u64,
    signed: bool,
    round_nearest: bool,
) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let f = f64::from_bits(bits);
    if f.is_nan() {
        flags.ioc = true;
        return (0, flags);
    }
    let fv = f;
    let rounded = if round_nearest {
        f.round_ties_even()
    } else {
        f.trunc()
    };
    if signed {
        if fv > 2147483647.0 || (f.is_infinite() && f > 0.0) {
            flags.qc = true;
            return (0x7FFF_FFFF, flags);
        }
        if fv < -2147483648.0 || (f.is_infinite() && f < 0.0) {
            flags.qc = true;
            return (0x8000_0000, flags);
        }
        if rounded != fv {
            flags.ixc = true;
        }
        (rounded as i64 as u32, flags)
    } else {
        if fv > 4294967295.0 || (f.is_infinite() && f > 0.0) {
            flags.qc = true;
            return (0xFFFF_FFFF, flags);
        }
        if fv < 0.0 {
            flags.qc = true;
            return (0, flags);
        }
        if rounded != fv {
            flags.ixc = true;
        }
        (rounded as u64 as u32, flags)
    }
}

/// f64 → f32（按 FPSCR 舍入模式；NaN 传播无异常）
pub fn cvt_f64_to_f32(fpu: &FpuRegisters, bits: u64) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let f = f64::from_bits(bits);
    if f.is_nan() {
        // NaN 传播（安静化），无异常标志
        let q = quiet_nan_f64(bits);
        return ((q >> 32) as u32 | 0x0040_0000, flags);
    }
    if is_denormal_f64(bits) {
        flags.idc = true;
    }
    let wide = f;
    let res = round_f64_per_mode_f32(fpu.rounding_mode(), wide);
    if res.is_infinite() && !f.is_infinite() {
        flags.ofc = true;
        flags.ixc = true;
    }
    if is_denormal_f32(res.to_bits()) {
        flags.ufc = true;
        flags.ixc = true;
    }
    if (res as f64) != wide {
        flags.ixc = true;
    }
    (res.to_bits(), flags)
}

// ==================== VCVT 定点转换（P4-补） ====================

/// f32 → 定点（VCVT.S16.F32 等）：固定朝零取整(Sm × 2^fbits)，
/// 饱和到目标宽度（超出范围 → IOC）。NaN → 0 + IOC；舍入发生 → IXC。
/// 注意：×2^fbits 为 2 的幂缩放，f64 中间量精确。
pub fn cvt_f32_to_fixed(
    fpu: &FpuRegisters,
    bits: u32,
    fbits: u8,
    signed: bool,
    width: u8,
) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let bits = f32_flush_input(fpu, bits, &mut flags);
    let f = f32::from_bits(bits);
    if f.is_nan() {
        flags.ioc = true;
        return (0, flags);
    }
    let scaled = (f as f64) * ((1u64 << fbits) as f64);
    let rounded = scaled.trunc();
    let (min, max) = if signed {
        (-(1i64 << (width - 1)), (1i64 << (width - 1)) - 1)
    } else {
        (0, (1i64 << width) - 1)
    };
    if rounded > max as f64 {
        flags.ioc = true;
        return (max as u32, flags);
    }
    if rounded < min as f64 {
        flags.ioc = true;
        return (min as u32, flags);
    }
    if rounded != scaled {
        flags.ixc = true;
    }
    (rounded as i64 as u32, flags)
}

/// 定点 → f32（VCVT.F32.S16 等）：符号/零扩展值 ÷ 2^fbits（2 的幂，f64 精确），
/// 按 FPSCR 舍入模式取 f32；不精确 → IXC。
pub fn cvt_fixed_to_f32(
    fpu: &FpuRegisters,
    bits: u32,
    fbits: u8,
    signed: bool,
    width: u8,
) -> (u32, FpOpFlags) {
    let mut flags = FpOpFlags::default();
    let raw = bits & if width == 16 { 0xFFFF } else { 0xFFFF_FFFF };
    let val = if signed {
        if width == 16 {
            (raw as u16 as i16) as f64
        } else {
            (raw as i32) as f64
        }
    } else {
        raw as f64
    };
    let exact = val / ((1u64 << fbits) as f64);
    let r = round_f64_per_mode_f32(fpu.rounding_mode(), exact);
    if (r as f64) != exact {
        flags.ixc = true;
    }
    (r.to_bits(), flags)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// VFP 立即数展开 golden（与汇编器输出一致）
    #[test]
    fn vfp_expand_imm_golden() {
        // 1.0 / 0.5 / 2.0 / 3.0 / 1.5 / 0.75 / -1.0 / -2.5
        assert_eq!(vfp_expand_imm(0x70, false), 0x3F80_0000);
        assert_eq!(vfp_expand_imm(0x60, false), 0x3F00_0000);
        assert_eq!(vfp_expand_imm(0x00, false), 0x4000_0000);
        assert_eq!(vfp_expand_imm(0x08, false), 0x4040_0000);
        assert_eq!(vfp_expand_imm(0x78, false), 0x3FC0_0000);
        assert_eq!(vfp_expand_imm(0x68, false), 0x3F40_0000);
        assert_eq!(vfp_expand_imm(0xF0, false), 0xBF80_0000);
        assert_eq!(vfp_expand_imm(0x84, false), 0xC020_0000);
        // 双精度 1.0 / -2.5
        assert_eq!(vfp_expand_imm(0x70, true), 0x3FF0_0000_0000_0000);
        assert_eq!(vfp_expand_imm(0x84, true), 0xC004_0000_0000_0000);
    }

    #[test]
    fn fpu_register_file_alias() {
        let mut fpu = FpuRegisters::new();
        fpu.write_d(3, 0x0123_4567_89AB_CDEF);
        assert_eq!(fpu.read_s(6), 0x89AB_CDEF); // D3 = S6:S7
        assert_eq!(fpu.read_s(7), 0x0123_4567);
        assert_eq!(fpu.read_d(3), 0x0123_4567_89AB_CDEF);
        fpu.write_s(6, 0xFFFF_FFFF);
        assert_eq!(fpu.read_d(3) & 0xFFFF_FFFF, 0xFFFF_FFFF);
    }

    #[test]
    fn f32_add_flags() {
        let fpu = FpuRegisters::new();
        // 1.0 + 2.0 = 3.0（精确，无标志）
        let (res, flags) = f32_add(&fpu, 0x3F80_0000, 0x4000_0000);
        assert_eq!(res, 0x4040_0000);
        assert!(!flags.ioc && !flags.ixc && !flags.ofc && !flags.ufc && !flags.dzc);
        // 安静 NaN 原样传播，不置 IOC（Unicorn/QEMU golden）
        let (res, flags) = f32_add(&fpu, 0x7FC1_2345, 0x3F80_0000);
        assert_eq!(res, 0x7FC1_2345);
        assert!(!flags.ioc && !flags.ixc);
        // 信号 NaN 安静化并置 IOC
        let (res, flags) = f32_add(&fpu, 0x7F81_2345, 0x3F80_0000);
        assert_eq!(res, 0x7FC1_2345);
        assert!(flags.ioc && !flags.ixc);
        // 溢出：MAX + MAX → Inf + OFC + IXC
        let (res, flags) = f32_add(&fpu, 0x7F7F_FFFF, 0x7F7F_FFFF);
        assert_eq!(res, f32::INFINITY.to_bits());
        assert!(flags.ofc && flags.ixc);
    }

    #[test]
    fn f32_nan_priority_and_default_nan() {
        let mut fpu = FpuRegisters::new();
        // 任一操作数为信号 NaN 时优先传播该 NaN，即使另一操作数先出现且为安静 NaN
        let (res, flags) = f32_add(&fpu, 0x7FC1_1111, 0x7F82_2222);
        assert_eq!(res, 0x7FC2_2222);
        assert!(flags.ioc);
        // DN=1：所有 NaN 结果使用默认 NaN；信号 NaN 仍置 IOC
        fpu.fpscr = 1 << 25;
        let (res, flags) = f32_add(&fpu, 0x7FC1_1111, 0x3F80_0000);
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(!flags.ioc);
        let (res, flags) = f32_add(&fpu, 0x7F82_2222, 0x3F80_0000);
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_nan_result_preserves_flush_input_idc() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 1 << 24;
        let (res, flags) = f32_mul(&fpu, 0x007F_FFFF, 0x7FC0_0000);
        assert_eq!(res, 0x7FC0_0000);
        assert!(flags.idc && !flags.ioc && !flags.ixc);
    }

    #[test]
    fn f32_invalid_operations_set_ioc_without_ixc() {
        let fpu = FpuRegisters::new();
        let inf = 0x7F80_0000;
        let results = [
            f32_sub(&fpu, inf, inf),
            f32_mul(&fpu, 0, inf),
            f32_div(&fpu, 0, 0),
            f32_div(&fpu, inf, inf),
        ];
        for (res, flags) in results {
            assert_eq!(res, DEFAULT_NAN_F32);
            assert!(flags.ioc);
            assert!(!flags.ixc && !flags.dzc && !flags.ofc && !flags.ufc);
        }
    }

    #[test]
    fn f32_div_zero() {
        let fpu = FpuRegisters::new();
        let cases = [
            (0x3F80_0000, 0x0000_0000, 0x7F80_0000),
            (0x3F80_0000, 0x8000_0000, 0xFF80_0000),
            (0xBF80_0000, 0x0000_0000, 0xFF80_0000),
            (0xBF80_0000, 0x8000_0000, 0x7F80_0000),
        ];
        for (a, b, expected) in cases {
            let (res, flags) = f32_div(&fpu, a, b);
            assert_eq!(res, expected);
            assert!(flags.dzc && !flags.ioc && !flags.ixc);
        }
    }

    #[test]
    fn f32_denormal_and_flush_to_zero_flags() {
        let mut fpu = FpuRegisters::new();
        // 精确次正规结果不是下溢异常
        let (res, flags) = f32_mul(&fpu, 0x0080_0000, 0x3F00_0000);
        assert_eq!(res, 0x0040_0000);
        assert!(!flags.ufc && !flags.ixc && !flags.idc);
        // 非精确次正规结果置 UFC+IXC
        let (res, flags) = f32_div(&fpu, 0x0080_0000, 0x4040_0000);
        assert_eq!(res, 0x002A_AAAB);
        assert!(flags.ufc && flags.ixc);
        // FZ：次正规输入按有符号零处理并置 IDC
        fpu.fpscr = 1 << 24;
        let (res, flags) = f32_add(&fpu, 0x0000_0001, 0x3F80_0000);
        assert_eq!(res, 0x3F80_0000);
        assert!(flags.idc && !flags.ixc && !flags.ufc);
        // FZ：次正规输出刷成有符号零，只置 UFC（含精确次正规输出）
        let (res, flags) = f32_mul(&fpu, 0x0080_0000, 0x3F00_0000);
        assert_eq!(res, 0);
        assert!(flags.ufc && !flags.ixc);
        let (res, flags) = f32_div(&fpu, 0x8080_0000, 0x4040_0000);
        assert_eq!(res, 0x8000_0000);
        assert!(flags.ufc && !flags.ixc);
    }

    #[test]
    fn f32_directed_rounding_and_absorbed_operands() {
        let mut fpu = FpuRegisters::new();
        // 1/3：RP 向上，RM/RZ 向下（QEMU golden）
        fpu.fpscr = 1 << 22;
        let (res, flags) = f32_div(&fpu, 0x3F80_0000, 0x4040_0000);
        assert_eq!(res, 0x3EAA_AAAB);
        assert!(flags.ixc);
        fpu.fpscr = 2 << 22;
        assert_eq!(f32_div(&fpu, 0x3F80_0000, 0x4040_0000).0, 0x3EAA_AAAA);
        // 有限定向溢出仍置 OFC，且结果不是 Inf
        fpu.fpscr = 2 << 22;
        let (res, flags) = f32_add(&fpu, 0x7F7F_FFFF, 0x7F7F_FFFF);
        assert_eq!(res, 0x7F7F_FFFF);
        assert!(flags.ofc && flags.ixc);
        // 极小加数被 RN 吸收仍是不精确；RP 必须向下一可表示值调整
        fpu.fpscr = 1 << 22;
        let (res, flags) = f32_add(&fpu, 0x3F80_0000, 1);
        assert_eq!(res, 0x3F80_0001);
        assert!(flags.ixc);
        // -1 + 最小次正规数：RZ 向零调整到 0xBF7F_FFFF
        fpu.fpscr = 3 << 22;
        assert_eq!(f32_add(&fpu, 0xBF80_0000, 1).0, 0xBF7F_FFFF);
    }

    #[test]
    fn f32_overflow_uses_rounded_result() {
        let mut fpu = FpuRegisters::new();
        // MAX + 最小次正规数：精确结果略大于 MAX，但仅 RP 的舍入结果溢出。
        let cases = [
            (0, 0x7F7F_FFFF, false),
            (1 << 22, 0x7F80_0000, true),
            (2 << 22, 0x7F7F_FFFF, false),
            (3 << 22, 0x7F7F_FFFF, false),
        ];
        for (fpscr, expected, ofc) in cases {
            fpu.fpscr = fpscr;
            let (res, flags) = f32_add(&fpu, 0x7F7F_FFFF, 1);
            assert_eq!(res, expected, "FPSCR={fpscr:#x}");
            assert_eq!(flags.ofc, ofc, "FPSCR={fpscr:#x}");
            assert!(flags.ixc, "FPSCR={fpscr:#x}");
        }
    }

    #[test]
    fn f32_exact_cancellation_zero_sign() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 2 << 22;
        let (res, flags) = f32_add(&fpu, 0x4080_0000, 0xC080_0000);
        assert_eq!(res, 0x8000_0000);
        assert!(!flags.ixc);
        assert_eq!(f32_add(&fpu, 0, 0).0, 0);
        assert_eq!(f32_add(&fpu, 0x8000_0000, 0x8000_0000).0, 0x8000_0000);
    }

    #[test]
    fn f32_fma_exact_cancellation_zero_sign() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 2 << 22;
        let (res, flags) = f32_mul_add(
            &fpu,
            0x46DC_5450,
            0xBF80_0000,
            0xC6DC_5450,
            true,
            false,
        );
        assert_eq!(res, 0x8000_0000);
        assert!(!flags.ixc);
        assert_eq!(f32_mul_add(&fpu, 0, 0x3F80_0000, 0, false, false).0, 0);
        assert_eq!(
            f32_mul_add(&fpu, 0x8000_0000, 0x3F80_0000, 0x8000_0000, false, false).0,
            0x8000_0000
        );
    }

    #[test]
    fn f32_fused_snan_addend_precedes_invalid_product() {
        let fpu = FpuRegisters::new();
        let (res, flags) = f32_mul_add(
            &fpu,
            0,
            0x7F80_0000,
            0x7F81_2345,
            false,
            false,
        );
        assert_eq!(res, 0x7FC1_2345);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_fused_fz_invalid_product_precedes_qnan() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 1 << 24;
        let (res, flags) = f32_mul_add(
            &fpu,
            1,
            0x7F80_0000,
            0x7FC1_2345,
            false,
            false,
        );
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ioc && flags.idc);
    }

    #[test]
    fn f32_mul_add_nan_and_invalid_operation() {
        let fpu = FpuRegisters::new();
        let one = 0x3F80_0000;
        let two = 0x4000_0000;
        let (res, flags) = f32_mul_add(&fpu, one, two, 0x7FC1_2345, false, false);
        assert_eq!(res, 0x7FC1_2345);
        assert!(!flags.ioc);
        let (res, flags) = f32_mul_add(&fpu, one, two, 0x7F81_2345, false, false);
        assert_eq!(res, 0x7FC1_2345);
        assert!(flags.ioc);
        // 0×Inf 即使加数为安静 NaN 也属于无效运算，返回默认 NaN + IOC
        let (res, flags) = f32_mul_add(&fpu, 0, 0x7F80_0000, 0x7FC1_2345, false, false);
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ioc && !flags.ixc);
    }

    #[test]
    fn f32_fma_fz_detects_tiny_before_rounding() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 0x0380_0000;
        let (res, flags) = f32_mul_add(
            &fpu,
            0x9614_0719,
            0x0080_0000,
            0x0080_0000,
            false,
            true,
        );
        assert_eq!(res, 0x8000_0000);
        assert!(flags.ufc && !flags.ixc && !flags.idc);
    }

    #[test]
    fn f32_nonfused_addend_nan_has_priority_over_signaling_product() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 3 << 22;
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0x0080_0001,
            0xFF86_FA74,
            0xFFC6_FA74,
            true,
            false,
        );
        assert_eq!(res, 0xFFC6_FA74);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_fused_signaling_product_nan_precedes_quiet_addend() {
        let fpu = FpuRegisters::new();
        let (res, flags) = f32_mul_add(
            &fpu,
            0x7F81_0004,
            0x4000_0000,
            0x7FC3_0003,
            true,
            true,
        );
        assert_eq!(res, 0x7FC1_0004);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_fma_nan_preserves_flush_input_idc() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 0x0180_0000;
        let (res, flags) = f32_mul_add(
            &fpu,
            0x007F_FFFF,
            0x604A_9B8A,
            0x7F81_2345,
            true,
            false,
        );
        assert_eq!(res, 0x7FC1_2345);
        assert!(flags.idc && flags.ioc);
    }

    #[test]
    fn f32_nonfused_qnan_addend_precedes_invalid_product() {
        let fpu = FpuRegisters::new();
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0,
            0x7F80_0000,
            0x7FC1_2345,
            false,
            false,
        );
        assert_eq!(res, 0x7FC1_2345);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_nonfused_invalid_product_preserves_negation() {
        let fpu = FpuRegisters::new();
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0,
            0x7F80_0000,
            0,
            true,
            false,
        );
        assert_eq!(res, 0xFFC0_0000);
        assert!(flags.ioc);
    }

    #[test]
    fn f32_nonfused_nan_preserves_product_overflow() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 0x0240_0000;
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0x3F80_0001,
            0xFF7F_FFFF,
            0x7FFF_FFFF,
            false,
            false,
        );
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ofc && flags.ixc && !flags.ufc);
    }

    #[test]
    fn f32_nonfused_nan_preserves_product_underflow() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 0x02C0_0000;
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0x28A9_6035,
            0x13EA_6011,
            0xFFC0_0000,
            true,
            false,
        );
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ufc && flags.ixc && !flags.ofc);
    }

    #[test]
    fn f32_nonfused_negates_product_after_rounding() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 2 << 22;
        let (res, _) = f32_mul_add_nonfused(
            &fpu,
            0x3F80_0001,
            0xDDAC_1211,
            0x8000_0001,
            false,
            true,
        );
        assert_eq!(res, 0x5DAC_1213);

        fpu.fpscr = 1 << 22;
        let (res, _) = f32_mul_add_nonfused(
            &fpu,
            1,
            0x8F5B_65FD,
            0xC000_0000,
            true,
            false,
        );
        assert_eq!(res, 0xC000_0000);
    }

    #[test]
    fn f32_negated_fma_nan_and_zero_sign() {
        let mut fpu = FpuRegisters::new();
        // VNMLA 的取反同样作用于传播 NaN 的符号位
        let (res, _) = f32_mul_add_nonfused(
            &fpu,
            0xFF7F_FFFF,
            0x7FC0_0000,
            0xFF80_0000,
            false,
            true,
        );
        assert_eq!(res, 0xFFC0_0000);
        // 加数 NaN 优先于乘积操作数 NaN；VFNMA 不翻转第二乘数 NaN
        let (res, _) = f32_mul_add(
            &fpu,
            0xFFC1_2345,
            0x3F80_0000,
            0x7FC0_0000,
            false,
            true,
        );
        assert_eq!(res, 0xFFC0_0000);
        let (res, _) = f32_mul_add(
            &fpu,
            0x3F80_0000,
            0x7FC1_2345,
            0x4000_0000,
            false,
            true,
        );
        assert_eq!(res, 0x7FC1_2345);
        // 无效运算生成默认 NaN，不随取反形式翻符号
        let (res, flags) = f32_mul_add_nonfused(
            &fpu,
            0xFF80_0000,
            0x3F80_0000,
            0x7F80_0000,
            false,
            true,
        );
        assert_eq!(res, DEFAULT_NAN_F32);
        assert!(flags.ioc);
        // VFNMA：-(−2^31 + (−2^31 × −1)) 在 RP 下为 +0（QEMU golden）
        fpu.fpscr = 1 << 22;
        let (res, _) = f32_mul_add(
            &fpu,
            0xCF00_0000,
            0xBF80_0000,
            0xCF00_0000,
            false,
            true,
        );
        assert_eq!(res, 0);
    }

    #[test]
    fn golden_vnmls_intermediate_underflow() {
        let mut h = Harness::new();
        h.cpu.fpu.fpscr = 0x0240_0010;
        h.cpu.fpu.write_s(0, 0xE290_38A4);
        h.cpu.fpu.write_s(1, 0x0550_D47F);
        h.cpu.fpu.write_s(2, 0x2326_B9A0);
        // 非融合 VNMLS 的中间乘积下溢；最终和为正规数也必须保留 UFC
        assert_eq!(h.exec_word(0xEE10_0A81), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0x6290_38A5);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 3), 0);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 4), 0);
    }

    #[test]
    fn cvt_fz_denormal_sets_idc_not_ixc() {
        let mut fpu = FpuRegisters::new();
        fpu.fpscr = 1 << 24;
        let (res, flags) = cvt_f32_to_int(&fpu, 1, true, false);
        assert_eq!(res, 0);
        assert!(flags.idc && !flags.ixc && !flags.ioc);
        let (res, flags) = cvt_f32_to_fixed(&fpu, 0x0040_0000, 8, true, 16);
        assert_eq!(res, 0);
        assert!(flags.idc && !flags.ixc && !flags.ioc);
    }

    #[test]
    fn cvt_vcvtr_obeys_fpscr_rounding_mode() {
        let mut fpu = FpuRegisters::new();
        // VCVTR 使用 FPSCR.RMode；普通 VCVT 才固定朝零舍入。
        let cases = [
            (0, 120, -120i32 as u32),
            (1 << 22, 120, -119i32 as u32),
            (2 << 22, 119, -120i32 as u32),
            (3 << 22, 119, -119i32 as u32),
        ];
        for (fpscr, positive, negative) in cases {
            fpu.fpscr = fpscr;
            let (res, flags) = cvt_f32_to_int(&fpu, 0x42EF_0000, true, true);
            assert_eq!(res, positive, "FPSCR={fpscr:#x}");
            assert!(flags.ixc && !flags.ioc, "FPSCR={fpscr:#x}");
            let (res, flags) = cvt_f32_to_int(&fpu, 0xC2EF_0000, true, true);
            assert_eq!(res, negative, "FPSCR={fpscr:#x}");
            assert!(flags.ixc && !flags.ioc, "FPSCR={fpscr:#x}");
        }
    }

    #[test]
    fn cvt_float_to_fixed_always_truncates() {
        let mut fpu = FpuRegisters::new();
        for mode in 0..4 {
            fpu.fpscr = mode << 22;
            let (res, flags) = cvt_f32_to_fixed(&fpu, 0x3FF3_3333, 8, true, 16);
            assert_eq!(res, 486, "mode={mode}");
            assert!(flags.ixc, "mode={mode}");
            let (res, flags) = cvt_f32_to_fixed(&fpu, 0xBFF3_3333, 8, true, 16);
            assert_eq!(res, -486i32 as u32, "mode={mode}");
            assert!(flags.ixc, "mode={mode}");
            let (res, flags) = cvt_f32_to_fixed(&fpu, 1, 8, true, 16);
            assert_eq!(res, 0, "mode={mode}");
            assert!(flags.ixc, "mode={mode}");
        }
    }

    #[test]
    fn cvt_out_of_range_sets_ioc_not_qc() {
        let fpu = FpuRegisters::new();
        let (res, flags) = cvt_f32_to_int(&fpu, 0x7F80_0000, true, false);
        assert_eq!(res, 0x7FFF_FFFF);
        assert!(flags.ioc && !flags.qc);
        let (res, flags) = cvt_f32_to_int(&fpu, 0xBF80_0000, false, false);
        assert_eq!(res, 0);
        assert!(flags.ioc && !flags.qc);
        // 朝零舍入后位于范围内的负小数：IXC，而非无效运算
        let (res, flags) = cvt_f32_to_int(&fpu, (-0.1f32).to_bits(), false, false);
        assert_eq!(res, 0);
        assert!(!flags.ioc && !flags.qc && flags.ixc);
        let (res, flags) = cvt_f32_to_fixed(&fpu, 0x7F80_0000, 8, true, 16);
        assert_eq!(res, 0x7FFF);
        assert!(flags.ioc && !flags.qc);
    }

    #[test]
    fn f64_exactness_helpers() {
        // 1.0 + 2.0 = 3.0 精确
        assert!(f64_add_exact(1.0, 2.0));
        // 1.0 + 2^-53 不精确
        assert!(!f64_add_exact(1.0, 2f64.powi(-53)));
        // 1.5 × 2.0 = 3.0 精确
        assert!(f64_mul_exact(1.5, 2.0));
        // 0.1 × 0.2 不精确
        assert!(!f64_mul_exact(0.1, 0.2));
        // 1.0 / 4.0 精确
        assert!(f64_div_exact(1.0, 4.0));
        // 1.0 / 3.0 不精确
        assert!(!f64_div_exact(1.0, 3.0));
    }

    // ============ P5-补：f64 定向舍入 + VSQRT IXC + CPACR ============

    /// f64 定向舍入：RP/RM/RZ（1.0 + 0.1，精确结果略小于 RN 值）
    #[test]
    fn f64_directed_rounding_add() {
        let mut fpu = FpuRegisters::new();
        // RN：1.0 + 0.1 → 0x3FF1_9999_9999_999A（1.1000000000000000888，精确 sig 分数 .625 向上取整）
        let rn = f64_add(&fpu, 1.0f64.to_bits(), 0.1f64.to_bits()).0;
        assert_eq!(rn, 0x3FF1_9999_9999_999A);
        // 精确 < RN（rel = Less）
        assert_eq!(
            f64_add_relation(1.0, 0.1, f64::from_bits(rn)),
            Ordering::Less
        );
        // RP（向 +∞）：精确 < RN → 保持 RN
        fpu.fpscr = 1 << 22;
        let (rp, flags) = f64_add(&fpu, 1.0f64.to_bits(), 0.1f64.to_bits());
        assert_eq!(rp, 0x3FF1_9999_9999_999A);
        assert!(flags.ixc);
        // RM（向 −∞）：精确 < RN → next_down
        fpu.fpscr = 2 << 22;
        let (rm, _) = f64_add(&fpu, 1.0f64.to_bits(), 0.1f64.to_bits());
        assert_eq!(rm, 0x3FF1_9999_9999_9999);
        // RZ（向零）：正数同 RM
        fpu.fpscr = 3 << 22;
        let (rz, _) = f64_add(&fpu, 1.0f64.to_bits(), 0.1f64.to_bits());
        assert_eq!(rz, 0x3FF1_9999_9999_9999);
    }

    /// f64 定向舍入：乘法（0.1 × 0.2，不精确）与除法（1/3）
    #[test]
    fn f64_directed_rounding_mul_div() {
        let mut fpu = FpuRegisters::new();
        let rn = f64_mul(&fpu, 0.1f64.to_bits(), 0.2f64.to_bits()).0;
        let rel = f64_mul_relation(0.1, 0.2, f64::from_bits(rn));
        // RP：rel = Greater → next_up（位模式 +1）；否则保持 RN
        fpu.fpscr = 1 << 22;
        let rp = f64_mul(&fpu, 0.1f64.to_bits(), 0.2f64.to_bits()).0;
        let expected_rp = if rel == Ordering::Greater {
            rn + 1
        } else {
            rn
        };
        assert_eq!(rp, expected_rp);
        // RZ：正数 → 结果 ≤ RN
        fpu.fpscr = 3 << 22;
        let rz = f64_mul(&fpu, 0.1f64.to_bits(), 0.2f64.to_bits()).0;
        assert!(rz <= rn);
        // 除法 1/3：RN = 0x3FD5_5555_5555_5555，精确 1/3 > RN → RP = +1
        let rn3 = f64_div(&fpu, 1.0f64.to_bits(), 3.0f64.to_bits()).0;
        assert_eq!(rn3, 0x3FD5_5555_5555_5555);
        fpu.fpscr = 1 << 22;
        let rp3 = f64_div(&fpu, 1.0f64.to_bits(), 3.0f64.to_bits()).0;
        assert_eq!(rp3, 0x3FD5_5555_5555_5556);
        fpu.fpscr = 2 << 22;
        let rm3 = f64_div(&fpu, 1.0f64.to_bits(), 3.0f64.to_bits()).0;
        assert_eq!(rm3, 0x3FD5_5555_5555_5555);
    }

    /// 精确结果路径：可精确表示的加法在任意舍入模式下不变（rel = Equal）
    #[test]
    fn f64_directed_rounding_exact_case() {
        let mut fpu = FpuRegisters::new();
        // 1.5 + 2.25 = 3.75 精确
        for mode in [0u32, 1, 2, 3] {
            fpu.fpscr = mode << 22;
            let (r, flags) = f64_add(&fpu, 1.5f64.to_bits(), 2.25f64.to_bits());
            assert_eq!(r, 3.75f64.to_bits());
            assert!(!flags.ixc);
        }
        // 1.0 / 4.0 精确（除法余数为 0 → rel = Equal）
        fpu.fpscr = 1 << 22;
        let (r, flags) = f64_div(&fpu, 1.0f64.to_bits(), 4.0f64.to_bits());
        assert_eq!(r, 0.25f64.to_bits());
        assert!(!flags.ixc);
    }

    /// f64 加/减/乘的精确关系判定（与 RN 结果的方向）
    #[test]
    fn f64_relation_helpers() {
        // 1.0 + 0.1：精确 < RN（sig 分数 .625 向上取整）
        let rn = (1.0f64 + 0.1f64).to_bits();
        assert_eq!(
            f64_add_relation(1.0, 0.1, f64::from_bits(rn)),
            Ordering::Less
        );
        // 1.0 + 2.0 = 3.0 精确
        assert_eq!(f64_add_relation(1.0, 2.0, 3.0), Ordering::Equal);
        // 0.1 × 0.2 不精确
        assert_ne!(f64_mul_relation(0.1, 0.2, 0.1 * 0.2), Ordering::Equal);
        // 减法：1.0 - 0.1 不精确（精确值 0x...6666 舍入到 0x...6668 = r，精确 < r）
        assert_eq!(f64_add_relation(1.0, -0.1, 1.0 - 0.1), Ordering::Less);
        // 精确减法：1.5 - 0.25 = 1.25 可表示
        assert_eq!(f64_add_relation(1.5, -0.25, 1.25), Ordering::Equal);
    }

    #[test]
    fn f64_add_flags() {
        let fpu = FpuRegisters::new();
        let (res, flags) = f64_add(&fpu, 0x3FF0_0000_0000_0000, 0x4000_0000_0000_0000);
        assert_eq!(res, 0x4008_0000_0000_0000); // 1.0 + 2.0 = 3.0
        assert!(!flags.ioc && !flags.ixc && !flags.ofc && !flags.ufc && !flags.dzc);
        // 1.0 + 2^-53 → 不精确
        let (_, flags) = f64_add(&fpu, 1.0f64.to_bits(), (2f64.powi(-53)).to_bits());
        assert!(flags.ixc);
    }

    #[test]
    fn rounding_mode_helpers() {
        let mut fpu = FpuRegisters::new();
        assert_eq!(fpu.rounding_mode(), FpRounding::Nearest);
        fpu.fpscr |= 3 << 22;
        assert_eq!(fpu.rounding_mode(), FpRounding::Zero);
    }

    // ==================== 指令级 golden 测试（GIVEN/WHEN/THEN） ====================
    // 编码均由 arm-none-eabi-as -mcpu=cortex-m4/-m7 汇编验证

    use crate::engine::exec::ExecOutcome;
    use crate::engine::test_util::Harness;

    fn f32(v: f32) -> u32 {
        v.to_bits()
    }

    #[test]
    fn golden_vmov_reg() {
        // GIVEN: S1 = 1.5
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(1.5));
        // WHEN: VMOV.F32 S0, S1（0xEEB0 0A60）
        assert_eq!(h.exec_word(0xEEB0_0A60), ExecOutcome::Continue);
        // THEN: S0 = 1.5
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.5));
        // 高寄存器：VMOV.F32 S16, S17（0xEEB0 8A68）
        h.cpu.fpu.write_s(17, f32(-2.25));
        assert_eq!(h.exec_word(0xEEB0_8A68), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(16), f32(-2.25));
    }

    #[test]
    fn golden_vmov_core_roundtrip() {
        // GIVEN: R1 = 0x3F80_0000（1.0 的位模式）
        let mut h = Harness::new();
        h.cpu.regs[1] = f32(1.0);
        // WHEN: VMOV S0, R1（0xEE00 1A10）
        assert_eq!(h.exec_word(0xEE00_1A10), ExecOutcome::Continue);
        // THEN: S0 = 1.0
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.0));
        // WHEN: VMOV R2, S0（0xEE10 2A10）
        assert_eq!(h.exec_word(0xEE10_2A10), ExecOutcome::Continue);
        // THEN: R2 = 1.0 位模式
        assert_eq!(h.cpu.regs[2], f32(1.0));
        // 高寄存器：VMOV R3, S16（0xEE18 3A10）
        h.cpu.fpu.write_s(16, f32(3.5));
        assert_eq!(h.exec_word(0xEE18_3A10), ExecOutcome::Continue);
        assert_eq!(h.cpu.regs[3], f32(3.5));
    }

    #[test]
    fn golden_vmov_imm() {
        // GIVEN: 空
        let mut h = Harness::new();
        // WHEN: VMOV.F32 S0, #1.0（0xEEB7 0A00）
        assert_eq!(h.exec_word(0xEEB7_0A00), ExecOutcome::Continue);
        // THEN: S0 = 1.0
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.0));
        // WHEN: VMOV.F32 S1, #-2.5（0xEEF8 0A04：imm8=0x84，Vd=S1）
        assert_eq!(h.exec_word(0xEEF8_0A04), ExecOutcome::Continue);
        // THEN: S1 = -2.5
        assert_eq!(h.cpu.fpu.read_s(1), f32(-2.5));
        // 高寄存器：VMOV.F32 S16, #1.0（0xEEB7 8A00）
        assert_eq!(h.exec_word(0xEEB7_8A00), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(16), f32(1.0));
    }

    #[test]
    fn golden_vadd_f32() {
        // GIVEN: S1 = 1.0，S2 = 2.0
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(1.0));
        h.cpu.fpu.write_s(2, f32(2.0));
        // WHEN: VADD.F32 S0, S1, S2（0xEE30 0A81）
        assert_eq!(h.exec_word(0xEE30_0A81), ExecOutcome::Continue);
        // THEN: S0 = 3.0，无异常标志
        assert_eq!(h.cpu.fpu.read_s(0), f32(3.0));
        assert_eq!(h.cpu.fpu.fpscr & 0xFF, 0);
    }

    #[test]
    fn golden_vsub_vmul_vdiv_f32() {
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(1.5));
        h.cpu.fpu.write_s(2, f32(2.0));
        // WHEN: VSUB.F32 S0, S1, S2（0xEE30 0AC1）→ 1.5 − 2.0 = −0.5
        assert_eq!(h.exec_word(0xEE30_0AC1), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(-0.5));
        // WHEN: VMUL.F32 S0, S1, S2（0xEE20 0A81）→ 1.5 × 2.0 = 3.0
        assert_eq!(h.exec_word(0xEE20_0A81), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(3.0));
        // WHEN: VDIV.F32 S0, S1, S2（0xEE80 0A81）→ 1.5 / 2.0 = 0.75
        assert_eq!(h.exec_word(0xEE80_0A81), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(0.75));
    }

    #[test]
    fn golden_vdiv_by_zero_sets_dzc() {
        // GIVEN: S1 = 1.0，S2 = 0.0
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(1.0));
        h.cpu.fpu.write_s(2, f32(0.0));
        // WHEN: VDIV.F32 S0, S1, S2
        assert_eq!(h.exec_word(0xEE80_0A81), ExecOutcome::Continue);
        // THEN: S0 = +Inf，FPSCR.DZC（bit1）置位
        assert_eq!(h.cpu.fpu.read_s(0), f32::INFINITY.to_bits());
        assert_ne!(h.cpu.fpu.fpscr & (1 << 1), 0);
    }

    #[test]
    fn golden_vmla_nonfused() {
        // GIVEN: S0 = 10.0，S1 = 1.5，S2 = 2.0
        let mut h = Harness::new();
        h.cpu.fpu.write_s(0, f32(10.0));
        h.cpu.fpu.write_s(1, f32(1.5));
        h.cpu.fpu.write_s(2, f32(2.0));
        // WHEN: VMLA.F32 S0, S1, S2（0xEE00 0A81）→ 10 + 1.5×2 = 13
        assert_eq!(h.exec_word(0xEE00_0A81), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(13.0));
        // WHEN: VMLS.F32 S0, S1, S2（0xEE00 0AC1）→ 13 − 3 = 10
        assert_eq!(h.exec_word(0xEE00_0AC1), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(10.0));
    }

    #[test]
    fn golden_vnmla_vnmls_vnmul() {
        let mut h = Harness::new();
        h.cpu.fpu.write_s(0, f32(4.0));
        h.cpu.fpu.write_s(1, f32(1.5));
        h.cpu.fpu.write_s(2, f32(2.0));
        // WHEN: VNMLA.F32 S0, S1, S2（0xEE10 0AC1）→ −(4 + 3) = −7
        assert_eq!(h.exec_word(0xEE10_0AC1), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(-7.0));
        // WHEN: VNMLS.F32 S0, S1, S2（0xEE10 0A81）→ −(S0 − 3) = −(−7 − 3) = 10
        assert_eq!(h.exec_word(0xEE10_0A81), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(10.0));
        // WHEN: VNMUL.F32 S0, S1, S2（0xEE20 0AC1）→ −(1.5 × 2) = −3
        assert_eq!(h.exec_word(0xEE20_0AC1), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(-3.0));
    }

    #[test]
    fn golden_vabs_vneg_vsqrt() {
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(-4.0));
        // WHEN: VABS.F32 S0, S1（0xEEB0 0AE0）
        assert_eq!(h.exec_word(0xEEB0_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(4.0));
        // WHEN: VNEG.F32 S0, S1（0xEEB1 0A60）
        assert_eq!(h.exec_word(0xEEB1_0A60), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(4.0)); // −(−4) = 4
                                                   // WHEN: VSQRT.F32 S0, S1（0xEEB1 0AE0，S1 = +4.0）→ sqrt(4) = 2
        h.cpu.fpu.write_s(1, f32(4.0));
        assert_eq!(h.exec_word(0xEEB1_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(2.0));
        // 负数开方 → 默认 NaN + IOC（bit0）
        h.cpu.fpu.write_s(1, f32(-1.0));
        assert_eq!(h.exec_word(0xEEB1_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), DEFAULT_NAN_F32);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
    }

    #[test]
    fn golden_vcmp_flags() {
        let mut h = Harness::new();
        // GIVEN: S0 = 1.0，S1 = 2.0
        h.cpu.fpu.write_s(0, f32(1.0));
        h.cpu.fpu.write_s(1, f32(2.0));
        // WHEN: VCMP.F32 S0, S1（0xEEB4 0A60）
        assert_eq!(h.exec_word(0xEEB4_0A60), ExecOutcome::Continue);
        // THEN: S0 < S1 → N=1，Z=C=V=0
        assert_eq!(h.cpu.fpu.fpscr & (0xF << 28), 1 << 31);
        // WHEN: VCMP.F32 S0, S0 → 相等 → Z=1, C=1
        assert_eq!(h.exec_word(0xEEB4_0A60), ExecOutcome::Continue); // S1 仍为 2.0？改 S0=S1 重比
        h.cpu.fpu.write_s(1, f32(1.0));
        assert_eq!(h.exec_word(0xEEB4_0A60), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.fpscr & (0xF << 28), (0b0110) << 28); // Z=1, C=1
                                                                   // WHEN: VCMP.F32 S0, #0.0（0xEEB5 0A40）→ 1.0 > 0.0 → C=1
        assert_eq!(h.exec_word(0xEEB5_0A40), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.fpscr & (0xF << 28), (0b0010) << 28); // C=1
    }

    #[test]
    fn golden_vcmp_fz_denormal_input() {
        let mut h = Harness::new();
        h.cpu.fpu.fpscr = 1 << 24;
        h.cpu.fpu.write_s(0, 1);
        // FZ：S0 的次正规输入按 +0 比较，Z=C=1，且只新增 IDC
        assert_eq!(h.exec_word(0xEEB5_0A40), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.fpscr & (0xF << 28), (0b0110) << 28);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 7), 0);
        assert_eq!(h.cpu.fpu.fpscr & 0xF, 0);
    }

    #[test]
    fn golden_vcmpe_nan_sets_ioc() {
        // GIVEN: S0 = NaN，S1 = 1.0
        let mut h = Harness::new();
        h.cpu.fpu.write_s(0, 0x7FC0_0000);
        h.cpu.fpu.write_s(1, f32(1.0));
        // WHEN: VCMPE.F32 S0, S1（0xEEB4 0AE0）
        assert_eq!(h.exec_word(0xEEB4_0AE0), ExecOutcome::Continue);
        // THEN: 无序 → C=1, V=1；IOC（bit0）置位
        assert_eq!(h.cpu.fpu.fpscr & (0xF << 28), (0b0011) << 28);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
    }

    #[test]
    fn golden_vcvt_s32_f32() {
        let mut h = Harness::new();
        // GIVEN: S1 = 1.9
        h.cpu.fpu.write_s(1, f32(1.9));
        // WHEN: VCVT.S32.F32 S0, S1（0xEEBD 0AE0，朝零舍入）
        assert_eq!(h.exec_word(0xEEBD_0AE0), ExecOutcome::Continue);
        // THEN: S0 = 1（位模式），IXC 置位（舍入发生）
        assert_eq!(h.cpu.fpu.read_s(0), 1);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 4), 0);
        // WHEN: VCVTR.S32.F32 S0, S1（0xEEBD 0A60，就近舍入）→ 1.9 → 2
        assert_eq!(h.exec_word(0xEEBD_0A60), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 2);
        // WHEN: VCVT.F32.S32 S0, S1（0xEEB8 0AE0：S1 持有整数 5）
        h.cpu.fpu.write_s(1, 5);
        assert_eq!(h.exec_word(0xEEB8_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(5.0));
        // INT32_MAX 不能精确表示为 f32：结果 2^31，且必须置 IXC
        h.cpu.fpu.fpscr = 0;
        h.cpu.fpu.write_s(1, 0x7FFF_FFFF);
        assert_eq!(h.exec_word(0xEEB8_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0x4F00_0000);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 4), 0);
    }

    #[test]
    fn golden_vcvt_u32_saturation() {
        // GIVEN: S1 = -1.0
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, f32(-1.0));
        // WHEN: VCVT.U32.F32 S0, S1（0xEEBC 0AE0）
        assert_eq!(h.exec_word(0xEEBC_0AE0), ExecOutcome::Continue);
        // THEN: S0 = 0，IOC 置位且 QC 保持清零
        assert_eq!(h.cpu.fpu.read_s(0), 0);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
        assert!(!h.cpu.fpu.qc());
        // 大正数 → 饱和 0xFFFF_FFFF
        h.cpu.fpu.write_s(1, f32(5e9));
        assert_eq!(h.exec_word(0xEEBC_0AE0), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0xFFFF_FFFF);
    }

    #[test]
    fn golden_vcvt_nan_sets_ioc() {
        // GIVEN: S1 = NaN
        let mut h = Harness::new();
        h.cpu.fpu.write_s(1, 0x7FC0_0000);
        // WHEN: VCVT.S32.F32 S0, S1
        assert_eq!(h.exec_word(0xEEBD_0AE0), ExecOutcome::Continue);
        // THEN: S0 = 0，IOC 置位
        assert_eq!(h.cpu.fpu.read_s(0), 0);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
    }

    /// VFPv4 融合乘加家族（VFMA/VFMS/VFNMA/VFNMS）——QEMU v11.0.2 探针实测语义
    /// （a=1.5, b=2.0, c=4.0）：vfma=7.0、vfms=1.0、vfnma=−7.0、vfnms=−1.0。
    #[test]
    fn golden_vfma_family_qemu_reference() {
        let mut h = Harness::new();
        // S0=a=1.5, S1=b=2.0, S2=c=4.0
        h.cpu.fpu.write_s(0, f32(1.5));
        h.cpu.fpu.write_s(1, f32(2.0));
        h.cpu.fpu.write_s(2, f32(4.0));
        // VFMA S2, S0, S1（0xEEA0 1A20）= Vd+Vn*Vm = 7.0
        assert_eq!(h.exec_word(0xEEA0_1A20), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(2), f32(7.0));
        // VFMS S2, S0, S1（0xEEA0 1A60）= Vd−Vn*Vm = 1.0
        h.cpu.fpu.write_s(2, f32(4.0));
        assert_eq!(h.exec_word(0xEEA0_1A60), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(2), f32(1.0));
        // VFNMA S2, S0, S1（0xEE90 1A60）= −(Vd+Vn*Vm) = −7.0
        h.cpu.fpu.write_s(2, f32(4.0));
        assert_eq!(h.exec_word(0xEE90_1A60), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(2), f32(-7.0));
        // VFNMS S2, S0, S1（0xEE90 1A20）= Vn*Vm−Vd = −1.0
        h.cpu.fpu.write_s(2, f32(4.0));
        assert_eq!(h.exec_word(0xEE90_1A20), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(2), f32(-1.0));
    }

    #[test]
    fn golden_f64_conversion_faults() {
        let mut h = Harness::new();
        // M4F 无 F64 转换：VCVT.F32.F64 与 VCVT.F64.F32 均为未定义指令
        for word in [0xEEB7_0BC1, 0xEEB7_2AE1] {
            assert_eq!(
                h.exec_word(word),
                ExecOutcome::Fault {
                    reason: crate::engine::FaultReason::UnimplementedInstr,
                }
            );
        }
    }

    #[test]
    fn golden_f64_arith_faults() {
        let mut h = Harness::new();
        // VADD/VMUL/VSUB/VDIV.F64 在 FPv4-SP 上均为未定义指令
        for word in [0xEE31_0B02, 0xEE21_0B02, 0xEE31_0B42, 0xEE81_0B02] {
            assert_eq!(
                h.exec_word(word),
                ExecOutcome::Fault {
                    reason: crate::engine::FaultReason::UnimplementedInstr,
                }
            );
        }
    }

    #[test]
    fn golden_f64_mla_vmov_cmp_faults() {
        let mut h = Harness::new();
        // F64 乘加、寄存器移动和比较均不属于 M4F 的 FPv4-SP 指令集
        for word in [0xEE01_0B02, 0xEEB0_3B40, 0xEEB4_0B41] {
            assert_eq!(
                h.exec_word(word),
                ExecOutcome::Fault {
                    reason: crate::engine::FaultReason::UnimplementedInstr,
                }
            );
        }
    }

    #[test]
    fn golden_vldr_vstr_roundtrip() {
        // GIVEN: R1 = 0x2000_0000（SRAM），S1 = 1.25
        let mut h = Harness::new();
        h.cpu.regs[1] = 0x2000_0000;
        h.cpu.fpu.write_s(1, f32(1.25));
        // WHEN: VSTR S1, [R1, #4]（0xEDC1 0A01：S1 → bit22=1）
        assert_eq!(h.exec_word(0xEDC1_0A01), ExecOutcome::Continue);
        // THEN: 内存 [0x2000_0004] = 1.25 位模式
        assert_eq!(h.mem.read_u32(0x2000_0004).unwrap(), f32(1.25));
        // WHEN: VLDR S0, [R1, #4]（0xED91 0A01）
        assert_eq!(h.exec_word(0xED91_0A01), ExecOutcome::Continue);
        // THEN: S0 = 1.25
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.25));
        // 负偏移：VLDR S16, [R2, #-8]（0xED12 8A02）
        h.cpu.regs[2] = 0x2000_000C;
        h.mem.write_u32(0x2000_0004, f32(-3.5)).unwrap();
        assert_eq!(h.exec_word(0xED12_8A02), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(16), f32(-3.5));
    }

    #[test]
    fn golden_vldr_double() {
        // GIVEN: R1 = 0x2000_0000
        let mut h = Harness::new();
        h.cpu.regs[1] = 0x2000_0000;
        h.cpu.fpu.write_d(0, 2.5f64.to_bits());
        // WHEN: VSTR D0, [R1, #8]（0xED81 0B02）
        assert_eq!(h.exec_word(0xED81_0B02), ExecOutcome::Continue);
        // THEN: 内存低字 = D0 低 32 位，高字 = 高 32 位
        assert_eq!(
            h.mem.read_u32(0x2000_0008).unwrap(),
            2.5f64.to_bits() as u32
        );
        assert_eq!(
            h.mem.read_u32(0x2000_000C).unwrap(),
            (2.5f64.to_bits() >> 32) as u32
        );
        // WHEN: VLDR D2, [R1, #8]（0xED91 2B02）
        assert_eq!(h.exec_word(0xED91_2B02), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_d(2), 2.5f64.to_bits());
    }

    #[test]
    fn golden_vmov_core_double() {
        // GIVEN: R1 = 0x89AB_CDEF，R2 = 0x0123_4567
        let mut h = Harness::new();
        h.cpu.regs[1] = 0x89AB_CDEF;
        h.cpu.regs[2] = 0x0123_4567;
        // WHEN: VMOV D0, R1, R2（0xEC42 1B10）
        assert_eq!(h.exec_word(0xEC42_1B10), ExecOutcome::Continue);
        // THEN: D0 = 0x0123_4567_89AB_CDEF
        assert_eq!(h.cpu.fpu.read_d(0), 0x0123_4567_89AB_CDEF);
        // WHEN: VMOV R3, R4, D0（0xEC54 3B10：Rt2=R4）
        assert_eq!(h.exec_word(0xEC54_3B10), ExecOutcome::Continue);
        // THEN: R3 = 低 32 位，R4 = 高 32 位
        assert_eq!(h.cpu.regs[3], 0x89AB_CDEF);
        assert_eq!(h.cpu.regs[4], 0x0123_4567);
    }

    #[test]
    fn golden_vldr_unaligned_faults() {
        // GIVEN: R1 = 0x2000_0002（非 4 字节对齐）
        let mut h = Harness::new();
        h.cpu.regs[1] = 0x2000_0002;
        // WHEN: VLDR S0, [R1]（0xED91 0A00）
        let outcome = h.exec_word(0xED91_0A00);
        // THEN: UnalignedAccess 故障，S0 不变
        assert_eq!(
            outcome,
            ExecOutcome::Fault {
                reason: crate::engine::FaultReason::UnalignedAccess {
                    address: 0x2000_0002
                }
            }
        );
    }

    // ============ P4-补：VLDM/VSTM + VCVT 定点 golden（编码经 arm-none-eabi-as 实测） ============

    /// VSTMIA/VLDMIA 单精度多寄存器往返
    #[test]
    fn golden_vstm_vldm_roundtrip() {
        // GIVEN: R0 = 0x2000_0000，S0-S3 = 1.0/2.0/3.0/4.0
        let mut h = Harness::new();
        h.cpu.regs[0] = 0x2000_0000;
        for (i, v) in [1.0f32, 2.0, 3.0, 4.0].iter().enumerate() {
            h.cpu.fpu.write_s(i, v.to_bits());
        }
        // WHEN: VSTMIA r0, {s0-s3}（0xEC80 0A04）
        assert_eq!(h.exec_word(0xEC80_0A04), ExecOutcome::Continue);
        // THEN: 内存依次为 1.0/2.0/3.0/4.0
        for (i, v) in [1.0f32, 2.0, 3.0, 4.0].iter().enumerate() {
            assert_eq!(h.mem.read_u32(0x2000_0000 + i as u32 * 4).unwrap(), v.to_bits());
        }
        // WHEN: VLDMIA r0, {s0-s3}（0xEC90 0A04）
        h.cpu.fpu.write_s(0, 0);
        h.cpu.fpu.write_s(1, 0);
        h.cpu.fpu.write_s(2, 0);
        h.cpu.fpu.write_s(3, 0);
        h.cpu.regs[0] = 0x2000_0000;
        assert_eq!(h.exec_word(0xEC90_0A04), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.0));
        assert_eq!(h.cpu.fpu.read_s(1), f32(2.0));
        assert_eq!(h.cpu.fpu.read_s(2), f32(3.0));
        assert_eq!(h.cpu.fpu.read_s(3), f32(4.0));
    }

    /// VLDMIA 回写 + VSTMDB 先减后存
    #[test]
    fn golden_vldm_writeback_vstmdb() {
        let mut h = Harness::new();
        // VSTMDB r0!, {s0-s3}：R0 = 0x2000_0010 → 数据写入 0x2000_0000..0x2000_000C，R0 回写 0x2000_0000
        h.cpu.regs[0] = 0x2000_0010;
        for (i, v) in [1.0f32, 2.0, 3.0, 4.0].iter().enumerate() {
            h.cpu.fpu.write_s(i, v.to_bits());
        }
        assert_eq!(h.exec_word(0xED20_0A04), ExecOutcome::Continue);
        assert_eq!(h.cpu.regs[0], 0x2000_0000);
        assert_eq!(h.mem.read_u32(0x2000_0000).unwrap(), f32(1.0));
        assert_eq!(h.mem.read_u32(0x2000_000C).unwrap(), f32(4.0));
        // VLDMIA r0!, {s0-s3}：R0 = 0x2000_0000 → 加载后回写 0x2000_0010
        h.cpu.fpu.write_s(0, 0);
        h.cpu.regs[0] = 0x2000_0000;
        assert_eq!(h.exec_word(0xECB0_0A04), ExecOutcome::Continue);
        assert_eq!(h.cpu.regs[0], 0x2000_0010);
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.0));
        assert_eq!(h.cpu.fpu.read_s(3), f32(4.0));
    }

    /// VLDM/VSTM 双精度 + 高 S 寄存器（S16-S19，D 位）
    #[test]
    fn golden_vldm_double_and_s16() {
        let mut h = Harness::new();
        // 双精度：VSTMIA r0, {d0-d1}（0xEC80 0B04）
        h.cpu.regs[0] = 0x2000_0000;
        h.cpu.fpu.write_d(0, 2.5f64.to_bits());
        h.cpu.fpu.write_d(1, (-1.25f64).to_bits());
        assert_eq!(h.exec_word(0xEC80_0B04), ExecOutcome::Continue);
        assert_eq!(h.mem.read_u32(0x2000_0000).unwrap(), 2.5f64.to_bits() as u32);
        assert_eq!(h.mem.read_u32(0x2000_0008).unwrap(), (-1.25f64).to_bits() as u32);
        // VLDMIA r0, {d0-d1}（0xEC90 0B04）
        h.cpu.fpu.write_d(0, 0);
        h.cpu.fpu.write_d(1, 0);
        assert_eq!(h.exec_word(0xEC90_0B04), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_d(0), 2.5f64.to_bits());
        assert_eq!(h.cpu.fpu.read_d(1), (-1.25f64).to_bits());
        // S16-S19：VLDMIA r1!, {s16-s19}（0xECB1 8A04）
        for (i, v) in [1.5f32, -2.5, 3.5, -4.5].iter().enumerate() {
            h.mem.write_u32(0x2000_0000 + i as u32 * 4, v.to_bits()).unwrap();
        }
        h.cpu.regs[1] = 0x2000_0000;
        assert_eq!(h.exec_word(0xECB1_8A04), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(16), f32(1.5));
        assert_eq!(h.cpu.fpu.read_s(17), f32(-2.5));
        assert_eq!(h.cpu.fpu.read_s(18), f32(3.5));
        assert_eq!(h.cpu.fpu.read_s(19), f32(-4.5));
        assert_eq!(h.cpu.regs[1], 0x2000_0010);
    }

    /// VCVT.S16.F32：定点换算 + 饱和 → IOC
    #[test]
    fn golden_vcvt_s16_f32_fixed() {
        let mut h = Harness::new();
        // GIVEN: S0 = 1.5（Q15 定点 fbits=8 → 1.5×256 = 384）
        h.cpu.fpu.write_s(0, f32(1.5));
        // WHEN: VCVT.S16.F32 S0, S0, #8（0xEEBE 0A44）
        assert_eq!(h.exec_word(0xEEBE_0A44), ExecOutcome::Continue);
        // THEN: S0 = 384（位模式），QC 不置位
        assert_eq!(h.cpu.fpu.read_s(0), 384);
        assert!(!h.cpu.fpu.qc());
        // 饱和：S0 = 1000.0 → 1000×256 = 256000 > 32767 → 饱和 32767 + IOC
        h.cpu.fpu.write_s(0, f32(1000.0));
        assert_eq!(h.exec_word(0xEEBE_0A44), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0) as i32, 32767);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
        assert!(!h.cpu.fpu.qc());
    }

    /// VCVT.F32.S16：定点 → 浮点
    #[test]
    fn golden_vcvt_f32_s16_fixed() {
        let mut h = Harness::new();
        // GIVEN: S0 = 384（Q15：384 / 256 = 1.5）
        h.cpu.fpu.write_s(0, 384);
        // WHEN: VCVT.F32.S16 S0, S0, #8（0xEEBA 0A44）
        assert_eq!(h.exec_word(0xEEBA_0A44), ExecOutcome::Continue);
        // THEN: S0 = 1.5
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.5));
        // 负值：-0.5 → -128 / 256 = -0.5
        h.cpu.fpu.write_s(0, 0xFFFF_FF80u32); // -128 符号扩展
        assert_eq!(h.exec_word(0xEEBA_0A44), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(-0.5));
    }

    /// VCVT.S32.F32 #16 与 VCVT.F32.S32 #16（Q16.16）
    #[test]
    fn golden_vcvt_s32_f32_q16() {
        let mut h = Harness::new();
        // 1.5 × 65536 = 98304
        h.cpu.fpu.write_s(0, f32(1.5));
        // WHEN: VCVT.S32.F32 S0, S0, #16（0xEEBE 0AC8）
        assert_eq!(h.exec_word(0xEEBE_0AC8), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 98304);
        // WHEN: VCVT.F32.S32 S0, S0, #16（0xEEBA 0AC8）→ 98304 / 65536 = 1.5
        assert_eq!(h.exec_word(0xEEBA_0AC8), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), f32(1.5));
        // 饱和：S0 = 1e10 → 超 2^31 → 饱和 0x7FFF_FFFF + IOC
        h.cpu.fpu.write_s(0, f32(1e10));
        assert_eq!(h.exec_word(0xEEBE_0AC8), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0x7FFF_FFFF);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
        assert!(!h.cpu.fpu.qc());
        // U32：负值 → 饱和 0 + IOC
        h.cpu.fpu.write_s(0, f32(-1.0));
        assert_eq!(h.exec_word(0xEEBF_0AC8), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
        assert!(!h.cpu.fpu.qc());
    }

    /// VCVT 定点 NaN → IOC；舍入 → IXC
    #[test]
    fn golden_vcvt_fixed_flags() {
        let mut h = Harness::new();
        // NaN → 0 + IOC
        h.cpu.fpu.write_s(0, 0x7FC0_0000);
        assert_eq!(h.exec_word(0xEEBE_0A44), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 0);
        assert_ne!(h.cpu.fpu.fpscr & 1, 0);
        // 0.1 × 256 = 25.6 → 固定朝零舍入为 25，IXC 置位
        h.cpu.fpu.write_s(0, f32(0.1));
        assert_eq!(h.exec_word(0xEEBE_0A44), ExecOutcome::Continue);
        assert_eq!(h.cpu.fpu.read_s(0), 25);
        assert_ne!(h.cpu.fpu.fpscr & (1 << 4), 0);
    }
}
