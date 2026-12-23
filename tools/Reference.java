// Optional offline benchmark adapter for the official JVM parser. No server startup or sockets.
import dev.slimevr.tracking.trackers.udp.*;
import java.net.*;
import java.nio.*;
import java.util.Arrays;

public class Reference {
    public static void main(String[] args) throws Exception {
        UDPProtocolParser parser = new UDPProtocolParser();
        InetAddress loop = InetAddress.getLoopbackAddress();
        UDPDevice device = new UDPDevice(new InetSocketAddress(loop, 1), loop, "fixture",
            BoardType.UNKNOWN, MCUType.UNKNOWN);
        ByteBuffer frame = ByteBuffer.allocate(31);
        frame.putInt(17).putLong(0).put((byte)0).put((byte)1)
            .putFloat(0).putFloat(0).putFloat(0).putFloat(1).put((byte)0);
        long[] ns = new long[51];
        long seq = 0;
        for (int run = -10; run < ns.length; ++run) {
            long start = System.nanoTime();
            for (int i = 0; i < 36000; i++) {
                frame.putLong(4, ++seq).rewind();
                UDPPacket[] result = parser.parse(frame, device);
                if (((UDPPacket17RotationData)result[0]).getDataType() != 1) throw new AssertionError();
            }
            if (run >= 0) ns[run] = System.nanoTime() - start;
        }
        Arrays.sort(ns);
        System.out.printf("Official parser 36000 frames, median %d ns, p95 %d ns%n", ns[25], ns[48]);
        device.lastPacketNumber = -1;
        device.totalPacketsReceived = device.acceptedPackets = 0;
        for (long id : new long[]{1,3,2,3,4}) {
            System.out.printf("seq=%d accepted=%s%n", id, device.isNextPacket(id));
        }
        System.out.println("Rejected arrivals: " + (device.totalPacketsReceived-device.acceptedPackets));
    }
}
