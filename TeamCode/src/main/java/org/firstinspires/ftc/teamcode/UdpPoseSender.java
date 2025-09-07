// UdpPoseSender.java
package org.firstinspires.ftc.teamcode;

import org.json.JSONObject;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

public class UdpPoseSender {
    private final String host;
    private final int port;
    private final double hz;
    private final String defaultSrc;
    private long lastNs = 0;

    public UdpPoseSender(String host, int port, double hz) {
        this(host, port, hz, "fused"); // compat: por defecto "fused"
    }
    public UdpPoseSender(String host, int port, double hz, String defaultSrc) {
        this.host = host; this.port = port; this.hz = Math.max(1.0, hz);
        this.defaultSrc = defaultSrc;
    }

    public void publishIfDue(double x, double y, double th) {
        publishIfDue(x, y, th, defaultSrc);
    }
    public void publishIfDue(double x, double y, double th, String src) {
        long now = System.nanoTime();
        double periodNs = 1e9 / hz;
        if (now - lastNs >= periodNs) {
            lastNs = now;
            publishInstant(x, y, th, src);
        }
    }
    public void publishInstant(double x, double y, double th, String src) {
        try (DatagramSocket sock = new DatagramSocket()) {
            JSONObject obj = new JSONObject();
            obj.put("x_m", x);
            obj.put("y_m", y);
            obj.put("th_rad", th);
            obj.put("stamp", System.currentTimeMillis()/1000.0);
            obj.put("src", src);
            byte[] data = obj.toString().getBytes();
            DatagramPacket pkt = new DatagramPacket(data, data.length, InetAddress.getByName(host), port);
            sock.send(pkt);
        } catch (Exception ignored) {}
    }
}