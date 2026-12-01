#include "cpu_common.h"

/* 寄存器编码 0..14 为有效寄存器，15 是 RNONE。 */
static int is_reg(int r) { return r >= 0 && r < RNONE; }

/* 每个阶段通过 CPU 结构体中的暂存值传递数据。 */
void fetch(CPU *cpu)
{
    enum { USE_RA = 1, USE_RB = 2, USE_BOTH = USE_RA | USE_RB };
    static const struct {
        unsigned used_regs;
        int has_valC;
        int max_ifun;
    } formats[] = {
        /* 实际使用的寄存器，是否有 8 字节 valC，最大 ifun */
        [I_HALT]   = {0,        0, 0},
        [I_NOP]    = {0,        0, 0},
        [I_RRMOVQ] = {USE_BOTH, 0, 6},  /* rrmovq 和 cmovXX */
        [I_IRMOVQ] = {USE_RB,   1, 0},
        [I_RMMOVQ] = {USE_BOTH, 1, 0},
        [I_MRMOVQ] = {USE_BOTH, 1, 0},
        [I_ALU]    = {USE_BOTH, 0, 3},  /* addq/subq/andq/xorq */
        [I_JMP]    = {0,        1, 6},  /* jmp 和条件跳转 */
        [I_CALL]   = {0,        1, 0},
        [I_RET]    = {0,        0, 0},
        [I_PUSHQ]  = {USE_RA,   0, 0},
        [I_POPQ]   = {USE_RA,   0, 0},
    };

    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;

    cpu->icode = (int)(byte0 >> 4);
    cpu->ifun = (int)(byte0 & 15);
    cpu->rA = RNONE;
    cpu->rB = RNONE;
    cpu->valC = 0;

    if (cpu->icode > I_POPQ ||
        cpu->ifun > formats[cpu->icode].max_ifun) {
        cpu->stat = INS;
        return;
    }

    uint64_t next = cpu->pc + 1;
    unsigned used_regs = formats[cpu->icode].used_regs;
    if (used_regs != 0) {
        uint64_t byte1 = read_mem(cpu, next, 1);
        if (cpu->stat != AOK) return;
        cpu->rA = (int)(byte1 >> 4);
        cpu->rB = (int)(byte1 & 15);

        if (((used_regs & USE_RA) && !is_reg(cpu->rA)) ||
            ((used_regs & USE_RB) && !is_reg(cpu->rB))) {
            cpu->stat = INS;
            return;
        }
        next++;
    }

    if (formats[cpu->icode].has_valC) {
        cpu->valC = read_mem(cpu, next, 8);
        if (cpu->stat != AOK) return;
        next += 8;
    }

    cpu->valP = next;
    if (cpu->icode == I_HALT) cpu->stat = HLT;
}

void decode(CPU *cpu)
{
    int srcA = RNONE, srcB = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
    case I_ALU:
    case I_RMMOVQ:
        srcA = cpu->rA;
        srcB = cpu->rB;
        break;
    case I_MRMOVQ:
        srcB = cpu->rB;
        break;
    case I_PUSHQ:                        /* pushq %rsp 压的是压栈前的旧值 */
        srcA = cpu->rA;
        srcB = RSP;
        break;
    case I_POPQ:
    case I_CALL:
    case I_RET:                          /* 栈指针隐式作为源寄存器 */
        srcA = RSP;
        srcB = RSP;
        break;
    default:
        break;
    }

    cpu->valA = (srcA == RNONE) ? 0 : cpu->reg[srcA];
    cpu->valB = (srcB == RNONE) ? 0 : cpu->reg[srcB];
}

void execute(CPU *cpu)
{
    cpu->valE = 0;
    cpu->cnd = 0;

    switch (cpu->icode) {
    case I_ALU: {
        uint64_t a = cpu->valA, b = cpu->valB, result = 0;
        switch (cpu->ifun) {
        case 0: result = a + b; break;
        case 1: result = b - a; break;   /* subq rA, rB 即 rB - rA */
        case 2: result = a & b; break;
        default: result = a ^ b; break;
        }
        cpu->valE = result;

        cpu->zf = (result == 0);
        cpu->sf = (int)((result >> 63) & 1);
        if (cpu->ifun <= 1) {
            int sa = (int)((a >> 63) & 1);
            int sb = (int)((b >> 63) & 1);
            int sr = cpu->sf;
            if (cpu->ifun == 0)
                cpu->of = (sa == sb && sr != sa);          /* a + b */
            else
                cpu->of = (sb != sa && sr != sb);          /* b - a */
        } else {
            cpu->of = 0;                /* andq/xorq 不产生有符号溢出 */
        }
        break;
    }
    case I_IRMOVQ:
        cpu->valE = cpu->valC;
        break;
    case I_RMMOVQ:
    case I_MRMOVQ:
        cpu->valE = cpu->valB + cpu->valC;
        break;
    case I_PUSHQ:
    case I_CALL:
        cpu->valE = cpu->valB - 8;
        break;
    case I_POPQ:
    case I_RET:
        cpu->valE = cpu->valB + 8;
        break;
    case I_RRMOVQ:                       /* ALU 计算 0 + valA */
        cpu->valE = cpu->valA;
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    case I_JMP:
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    default:
        break;
    }
}

void memory_stage(CPU *cpu)
{
    cpu->valM = 0;

    switch (cpu->icode) {
    case I_RMMOVQ:
    case I_PUSHQ:
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_CALL:
        write_mem(cpu, cpu->valE, 8, cpu->valP);
        break;
    case I_MRMOVQ:
        cpu->valM = read_mem(cpu, cpu->valE, 8);
        break;
    case I_POPQ:                         /* 读的是弹栈前的 rsp */
    case I_RET:
        cpu->valM = read_mem(cpu, cpu->valA, 8);
        break;
    default:
        break;
    }
}

void write_back(CPU *cpu)
{
    int dstE = RNONE, dstM = RNONE;

    switch (cpu->icode) {
    case I_RRMOVQ:
        if (cpu->cnd) dstE = cpu->rB;
        break;
    case I_ALU:
    case I_IRMOVQ:
        dstE = cpu->rB;
        break;
    case I_CALL:
    case I_RET:
    case I_PUSHQ:
        dstE = RSP;
        break;
    case I_POPQ:
        dstE = RSP;
        dstM = cpu->rA;                  /* 后写，valM 覆盖递增后的 rsp */
        break;
    case I_MRMOVQ:
        dstM = cpu->rA;
        break;
    default:
        break;
    }

    if (dstE != RNONE) cpu->reg[dstE] = cpu->valE;
    if (dstM != RNONE) cpu->reg[dstM] = cpu->valM;
}

void update_pc(CPU *cpu)
{
    uint64_t next = cpu->valP;

    switch (cpu->icode) {
    case I_CALL:
        next = cpu->valC;
        break;
    case I_JMP:
        next = cpu->cnd ? cpu->valC : cpu->valP;
        break;
    case I_RET:
        next = cpu->valM;
        break;
    default:
        break;
    }

    cpu->pc = next;
}
