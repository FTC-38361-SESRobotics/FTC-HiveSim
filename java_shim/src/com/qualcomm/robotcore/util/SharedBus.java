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

    private final RandomAccessFile cmdFile;
    private final RandomAccessFile stateFile;
    private final MappedByteBuffer cmd;
    private final MappedByteBuffer state;

    private int seq = 0;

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

    public int stateMotorCount() {
        return state.getInt(32);
    }

    public double stateMotor(int i) {
        return state.getDouble(36 + 8 * i);
    }

    public int stateSensorCount() {
        int off = 36 + 8 * stateMotorCount();
        return state.getInt(off);
    }

    public double stateSensor(int i) {
        int off = 36 + 8 * stateMotorCount() + 4;
        return state.getDouble(off + 8 * i);
    }

    /** 把这一步的指令写给 Python，然后等 tick 前进。 */
    public void commit(double[] motors, double[] servos, boolean finished)
            throws InterruptedException {
        cmd.order(ByteOrder.LITTLE_ENDIAN);
        int off = 0;
        cmd.putInt(off, MAGIC); off += 4;
        cmd.putInt(off, ++seq); off += 4;
        cmd.putInt(off, motors.length); off += 4;
        for (double m : motors) { cmd.putDouble(off, m); off += 8; }
        cmd.putInt(off, servos.length); off += 4;
        for (double s : servos) { cmd.putDouble(off, s); off += 8; }
        cmd.putInt(off, finished ? FLAG_FINISHED : 0);

        waitNextTick();
    }

    /** 阻塞直到 Python 走完下一步。 */
    public void waitNextTick() throws InterruptedException {
        int t0 = tick();
        long deadline = System.nanoTime() + 5_000_000_000L;  // 5 s 超时保护
        while (tick() == t0) {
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
