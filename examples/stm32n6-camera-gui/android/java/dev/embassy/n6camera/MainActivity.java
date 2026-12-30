package dev.embassy.n6camera;

import android.Manifest;
import android.app.NativeActivity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;
import android.os.Build;
import android.os.Bundle;
import android.system.ErrnoException;
import android.system.Os;
import android.view.WindowManager;

/** Gives the app, which is in Rust, the board: as a USB camera, or the network it is. */
public class MainActivity extends NativeActivity {
    private static final String USB_PERMISSION = "dev.embassy.n6camera.USB_PERMISSION";

    static {
        System.loadLibrary("stm32n6_camera_gui");
    }

    /**
     * The file descriptor of the camera, for uvc.rs, which duplicates it; or -1 once it is gone.
     */
    private static native void usb(int fd);

    /** Whether the app is on the screen, for aaudio.rs: no sound in the background. */
    private static native void visible(boolean visible);

    @Override
    protected void onStart() {
        super.onStart();
        visible(true);
    }

    @Override
    protected void onStop() {
        visible(false);
        super.onStop();
    }

    private UsbManager usb;
    /** The camera in use. */
    private UsbDevice camera;

    private final BroadcastReceiver usbEvents = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(intent.getAction())) {
                UsbDevice device = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
                if (device != null && device.equals(camera)) {
                    camera = null;
                    usb(-1);
                }
            } else {
                openCamera(false);
            }
        }
    };

    private ConnectivityManager connectivity;

    /**
     * The board is an Ethernet adapter without internet access: Android doesn't keep it up unless
     * an app asks for it, and sends the traffic of the apps over Wi-Fi or the mobile network.
     */
    private final ConnectivityManager.NetworkCallback board = new ConnectivityManager.NetworkCallback() {
        @Override
        public void onAvailable(Network network) {
            connectivity.bindProcessToNetwork(network);
        }

        @Override
        public void onLost(Network network) {
            connectivity.bindProcessToNetwork(null);
        }
    };

    /** Whether {@code device} is the board as a camera, not as a network adapter. */
    private static boolean isCamera(UsbDevice device) {
        if (device.getVendorId() != 0xc0de || device.getProductId() != 0xcafe) {
            return false;
        }
        for (int i = 0; i < device.getInterfaceCount(); i++) {
            if (device.getInterface(i).getInterfaceClass() == UsbConstants.USB_CLASS_VIDEO) {
                return true;
            }
        }
        return false;
    }

    private boolean mayFilm() {
        return checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED;
    }

    /** Open the camera, if it is plugged in, asking for the permissions first if {@code ask}. */
    private void openCamera(boolean ask) {
        if (camera != null) {
            return;
        }
        for (UsbDevice device : usb.getDeviceList().values()) {
            if (!isCamera(device)) {
                continue;
            }
            if (!mayFilm()) {
                if (ask) {
                    requestPermissions(new String[] {Manifest.permission.CAMERA}, 0);
                }
                return;
            }
            if (!usb.hasPermission(device)) {
                if (ask) {
                    int flags = Build.VERSION.SDK_INT >= 31 ? PendingIntent.FLAG_MUTABLE : 0;
                    Intent answer = new Intent(USB_PERMISSION).setPackage(getPackageName());
                    usb.requestPermission(device, PendingIntent.getBroadcast(this, 0, answer, flags));
                }
                return;
            }
            UsbDeviceConnection connection = usb.openDevice(device);
            if (connection != null) {
                camera = device;
                usb(connection.getFileDescriptor());
                connection.close();
            }
            return;
        }
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] permissions, int[] results) {
        if (mayFilm()) {
            openCamera(true);
        }
    }

    /** The board was plugged in. */
    @Override
    protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent);
        openCamera(true);
    }

    @Override
    protected void onCreate(Bundle state) {
        // adb shell am start -n dev.embassy.n6camera/.MainActivity --es board 10.0.2.2
        String address = getIntent().getStringExtra("board");
        if (address != null) {
            try {
                Os.setenv("N6_CAMERA", address, true);
            } catch (ErrnoException e) {
                throw new IllegalArgumentException(e);
            }
        } else {
            connectivity = getSystemService(ConnectivityManager.class);
            connectivity.requestNetwork(
                    new NetworkRequest.Builder()
                            .addTransportType(NetworkCapabilities.TRANSPORT_ETHERNET)
                            .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
                            .build(),
                    board);
        }
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        // Starts the Rust code.
        super.onCreate(state);

        usb = getSystemService(UsbManager.class);
        IntentFilter events = new IntentFilter(USB_PERMISSION);
        events.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(usbEvents, events, Context.RECEIVER_NOT_EXPORTED);
        } else {
            registerReceiver(usbEvents, events);
        }
        openCamera(true);
    }

    @Override
    protected void onDestroy() {
        unregisterReceiver(usbEvents);
        usb(-1);
        if (connectivity != null) {
            connectivity.unregisterNetworkCallback(board);
            connectivity.bindProcessToNetwork(null);
        }
        super.onDestroy();
    }
}
