package com.qualcomm.robotcore.util;

import java.io.IOException;
import java.io.RandomAccessFile;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.MappedByteBuffer;
import java.nio.channels.FileChannel;

/**
 * Java 侧的共享内存总线。协议见 {@code src/biobuzz_sim/javaauto/bus.py}。
 *
 * <p>约定：Java 只读 {@code state.bin}、只写 {@code cmd.bin}，Python 相反。
 * 两边各自单写单读，用 seq / tick 判断更新，不需要加锁。
 */
public final class SharedBus {

    public static final int MAGIC = 0x46544331;  // "FTC1"
    public static final int SIZE = 64 * 1024;
    public static final int FLAG_FINISHED = 1;
    public static final boolean DEBUG = System.getenv("FTC_BUS_DEBUG") != null;

    private final RandomAccessFile cmdFile;
    private final RandomAccessFile stateFile;
    private final MappedByteBuffer cmd;
    private final MappedByteBuffer state;

    private int seq = 0;   // 第一条指令的 seq = 1

    public SharedBus(String dir) throws IOException {
        cmdFile = new RandomAccessFile(dir + "/cmd.bin", "rw");
        stateFile = new RandomAccessFile(dir + "/state.bin", "rw");
        cmd = cmdFile.getChannel().map(FileChannel.MapMode.READ_WRITE, 0, SIZE);
        state = stateFile.getChannel().map(FileChannel.MapMode.READ_WRITE, 0, SIZE);
        cmd.order(ByteOrder.LITTLE_ENDIAN);
        state.order(ByteOrder.LITTLE_ENDIAN);
    }

    /** 模拟器时间（秒）。**程序里的所有计时都必须用这个，不能用墙钟。** */
    public double simTime() {
        state.order(ByteOrder.LITTLE_ENDIAN);
        return state.getDouble(8);
    }

    /** AUTO 阶段已过的秒数。 */
    public double elapsed() {
        return state.getDouble(16);
    }

    /** 当前 tick；tick 变化 = Python 又走了一步。 */
    public int tick() {
        return state.getInt(4);
    }

    public double opmodeActive() {
        return state.getDouble(24);
    }

    /**
     * 与 Python {@code bus.py} 的 {@code STATE_HEADER} 对齐：
     * {@code <iidddii>} = magic, tick, sim_time, elapsed, opmode_active,
     * n_motor_state, acked_seq → 共 40 字节。电机编码器从 40 起。
     */
    public static final int STATE_HEADER_SIZE = 40;   // 4+4+8+8+8+4+4
    public static final int ACKED_SEQ_OFFSET = 36;

    public int stateMotorCount() {
        return state.getInt(32);
    }

    /** 物理步长（毫秒）。由启动器按模拟器真实 timestep 设置。 */
    private double stepMs = 4.0;

    public void setStepMs(double ms) {
        if (ms > 0) {
            this.stepMs = ms;
        }
    }

    public double stepMs() {
        return stepMs;
    }

    /** 模拟器已经消费到的 cmd seq（-1 = 还没消费过任何一条）。 */
    public int ackedSeq() {
        state.order(ByteOrder.LITTLE_ENDIAN);
        // 启动瞬间 state 还没写过：返回 -1（= 未消费任何指令），
        // 否则读到全 0 会让 Java 以为自己的 seq=1 已经被消费，直接跑飞。
        if (state.getInt(0) != MAGIC) {
            return -1;
        }
        // acked_seq 在文件头固定偏移 36，不在电机数组后面。
        // 旧实现写成 36+8*n_motor，会读到编码器/传感器的位型，
        // 偶发得到大正数 → waitNextTick 立刻放行 → 程序瞬间跑飞
        // （2026-12-05 实测：AutoShoot 只留下 17 条自旋指令，车几乎不动）。
        return state.getInt(ACKED_SEQ_OFFSET);
    }

    public double stateMotor(int i) {
        return state.getDouble(STATE_HEADER_SIZE + 8 * i);
    }

    public int stateSensorCount() {
        int off = STATE_HEADER_SIZE + 8 * stateMotorCount();
        return state.getInt(off);
    }

    public double stateSensor(int i) {
        int off = STATE_HEADER_SIZE + 8 * stateMotorCount() + 4;
        return state.getDouble(off + 8 * i);
    }

    /** 把这一步的指令写给 Python，然后等 tick 前进。 */
    public void commit(double[] motors, double[] servos, boolean finished)
            throws InterruptedException {
        cmd.order(ByteOrder.LITTLE_ENDIAN);
        // 先记录当前 tick，再写完整个载荷，最后发布 seq：
        // 避免 Python 在 seq 更新瞬间读到旧/半写的 motors/servos/flags，
        // 也避免 t0 在 seq 写入之后才采样导致漏步。
        int t0 = tick();
        int nextSeq = ++seq;
        int off = 8;
        cmd.putInt(off, motors.length); off += 4;
        for (double m : motors) { cmd.putDouble(off, m); off += 8; }
        cmd.putInt(off, servos.length); off += 4;
        for (double s : servos) { cmd.putDouble(off, s); off += 8; }
        cmd.putInt(off, finished ? FLAG_FINISHED : 0);
        cmd.putInt(0, MAGIC);
        cmd.putInt(4, nextSeq);

        waitNextTick(t0);
    }

    /**
     * 阻塞直到模拟器**消费掉我刚写的那条指令**。
     */
    public void waitNextTick() throws InterruptedException {
        waitNextTick(tick());
    }

    private void waitNextTick(int t0) throws InterruptedException {
        int mine = seq;
        long deadline = System.nanoTime() + 5_000_000_000L;  // 5 s 超时保护
        // 两个条件任一满足就往下走：
        //   · 模拟器明确 ack 了我这条（acked >= mine）；
        //   · 或 tick 前进了（说明模拟器已经跑过一步）。
        // 只用 acked 会在启动瞬间死锁（那时 acked 还是初始值）。
        while (ackedSeq() < mine && tick() == t0) {
            Thread.sleep(0, 200_000);  // 0.2 ms
            if (System.nanoTime() > deadline) {
                return;                 // 超时放行，避免死锁
            }
        }
    }

    public void close() throws IOException {
        cmdFile.close();
        stateFile.close();
    }
}
