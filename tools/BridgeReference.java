// Offline protocol fixtures. Uses only generated message classes from the local JAR.
import dev.slimevr.desktop.platform.ProtobufMessages.*;
import java.nio.*;

public class BridgeReference {
    static void print(ProtobufMessage.Builder builder) throws Exception {
        byte[] data = builder.build().toByteArray();
        byte[] frame = ByteBuffer.allocate(data.length + 4).order(ByteOrder.LITTLE_ENDIAN)
            .putInt(data.length + 4).put(data).array();
        for (byte b : frame) System.out.printf("%02x", b);
        System.out.println();
        if (!ProtobufMessage.parseFrom(data).equals(builder.build())) throw new AssertionError();
    }
    public static void main(String[] args) throws Exception {
        print(ProtobufMessage.newBuilder().setVersion(Version.newBuilder().setProtocolVersion(2)));
        print(ProtobufMessage.newBuilder().setTrackerAdded(TrackerAdded.newBuilder()
            .setTrackerSerial("mock-head").setTrackerRole(19)));
        print(ProtobufMessage.newBuilder().setTrackerStatus(TrackerStatus.newBuilder()
            .setStatus(TrackerStatus.Status.OK)));
        print(ProtobufMessage.newBuilder().setPosition(Position.newBuilder()
            .setX(0).setY(1.75f).setZ(-2).setQw(1).setDataSource(Position.DataSource.FULL)));
        print(ProtobufMessage.newBuilder().setPosition(Position.newBuilder()
            .setTrackerId(1).setX(0).setY(1).setZ(-2).setQw(1)));
    }
}
