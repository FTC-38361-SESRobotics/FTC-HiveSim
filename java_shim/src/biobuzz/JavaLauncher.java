package biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.MotorBus;
import com.qualcomm.robotcore.util.SharedBus;

import java.io.IOException;
import java.lang.reflect.Constructor;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.Map;

/**
 * 把用户写的 OpMode 跑在模拟器上。
 *
 * <p>用法（由 {@code run_java_auto.py} 调用）：
 * {@code java biobuzz.JavaLauncher <主类名> <共享内存目录> <端口表json>}
 */
public final class JavaLauncher {

    public static void main(String[] args) throws Exception {
        // 强制 UTF-8 输出：中文 Windows 默认 GBK，Python 侧按 UTF-8
        // 解码会抛 UnicodeDecodeError 并让 exit code 丢失。
        System.setOut(new PrintStream(System.out, true, StandardCharsets.UTF_8));
        System.setErr(new PrintStream(System.err, true, StandardCharsets.UTF_8));
        if (args.length < 3) {
            System.err.println("用法: JavaLauncher <主类> <bus目录> <ports.json>");
            System.exit(2);
        }
        String mainClass = args[0];
        String busDir = args[1];
        String portsPath = args[2];

        Map<String, Object> ports = MiniJson.parse(
            new String(Files.readAllBytes(Paths.get(portsPath)),
                       StandardCharsets.UTF_8));

        // 把端口表灌进 HardwareMap 的静态表
        fill(HardwareMap.PORTS, ports.get("name_to_sim"));
        fill(HardwareMap.PORTS, ports.get("servo_name_to_sim"));
        fill(HardwareMap.PORTS, ports.get("sensor_name_to_sim"));
        fillInt(HardwareMap.MOTOR_INDEX, ports.get("motor_index"));
        fillInt(HardwareMap.SERVO_INDEX, ports.get("servo_index"));
        fillInt(HardwareMap.SENSOR_INDEX, ports.get("sensor_index"));

        int nMotor = (int) num(ports.get("n_motor"));
        int nServo = (int) num(ports.get("n_servo"));

        SharedBus bus = new SharedBus(busDir);
        Object stepMsObj = ports.get("step_ms");
        if (stepMsObj instanceof Number) {
            bus.setStepMs(((Number) stepMsObj).doubleValue());
        }

        Class<?> cls = Class.forName(mainClass);
        Constructor<?> ctor = cls.getDeclaredConstructor();
        ctor.setAccessible(true);
        Object opmode = ctor.newInstance();
        if (!(opmode instanceof LinearOpMode)) {
            System.err.println("[ERROR] " + mainClass
                + " 不是 LinearOpMode 的子类");
            System.exit(3);
        }
        LinearOpMode mode = (LinearOpMode) opmode;
        mode.initForSim(bus, nMotor, nServo);

        int exitCode = 0;
        try {
            mode.runOpMode();
            bus.commit(MotorBus.power, MotorBus.servo, true);
            System.out.println("[OK] 程序正常结束");
            System.out.flush();
        } catch (Throwable t) {
            System.err.println("[ERROR] 程序抛异常: " + t);
            t.printStackTrace();
            exitCode = 4;
        } finally {
            bus.close();
        }
        // 显式正常退出：MappedByteBuffer 未 unmap 时 JVM 可能以非 0 退出，
        // 而 Python 侧要按退出码判断程序是否正常结束。
        System.out.flush();
        System.err.flush();
        Runtime.getRuntime().halt(exitCode);
    }

    @SuppressWarnings("unchecked")
    private static void fill(Map<String, String> dst, Object src) {
        if (!(src instanceof Map)) return;
        for (Map.Entry<String, Object> e
                : ((Map<String, Object>) src).entrySet()) {
            dst.put(e.getKey(), String.valueOf(e.getValue()));
        }
    }

    @SuppressWarnings("unchecked")
    private static void fillInt(Map<String, Integer> dst, Object src) {
        if (!(src instanceof Map)) return;
        for (Map.Entry<String, Object> e
                : ((Map<String, Object>) src).entrySet()) {
            dst.put(e.getKey(), (int) num(e.getValue()));
        }
    }

    private static double num(Object o) {
        return o instanceof Number ? ((Number) o).doubleValue() : 0.0;
    }

    /** 极简 JSON 解析器：只用来读端口表，不追求通用性。 */
    static final class MiniJson {
        private final String s;
        private int i;

        private MiniJson(String s) { this.s = s; }

        static Map<String, Object> parse(String src) {
            MiniJson p = new MiniJson(src);
            p.ws();
            Map<String, Object> m = p.object();
            return m;
        }

        private void ws() {
            while (i < s.length()
                   && Character.isWhitespace(s.charAt(i))) i++;
        }

        private Map<String, Object> object() {
            Map<String, Object> m = new HashMap<>();
            expect('{');
            ws();
            if (i < s.length() && s.charAt(i) == '}') { i++; return m; }
            while (true) {
                ws();
                String k = string();
                ws();
                expect(':');
                ws();
                m.put(k, value());
                ws();
                if (i < s.length() && s.charAt(i) == ',') { i++; continue; }
                expect('}');
                break;
            }
            return m;
        }

        private Object value() {
            ws();
            char c = s.charAt(i);
            if (c == '{') return object();
            if (c == '"') return string();
            if (c == 't') { i += 4; return Boolean.TRUE; }
            if (c == 'f') { i += 5; return Boolean.FALSE; }
            if (c == 'n') { i += 4; return null; }
            int st = i;
            while (i < s.length() && "-+.eE0123456789".indexOf(s.charAt(i)) >= 0) i++;
            String num = s.substring(st, i);
            return num.contains(".") || num.contains("e") || num.contains("E")
                ? (Object) Double.parseDouble(num)
                : (Object) Long.parseLong(num);
        }

        private String string() {
            expect('"');
            StringBuilder b = new StringBuilder();
            while (i < s.length()) {
                char c = s.charAt(i++);
                if (c == '"') break;
                if (c == '\\') {
                    char e = s.charAt(i++);
                    switch (e) {
                        case 'n': b.append('\n'); break;
                        case 't': b.append('\t'); break;
                        case 'r': b.append('\r'); break;
                        case 'b': b.append('\b'); break;
                        case 'f': b.append('\f'); break;
                        case 'u':
                            b.append((char) Integer.parseInt(
                                s.substring(i, i + 4), 16));
                            i += 4;
                            break;
                        default: b.append(e);
                    }
                } else {
                    b.append(c);
                }
            }
            return b.toString();
        }

        private void expect(char c) {
            ws();
            if (i < s.length() && s.charAt(i) == c) i++;
        }
    }
}
