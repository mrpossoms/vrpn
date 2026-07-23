// Minimal VRPN tracker server for demonstrating streaming localization data
// into a SEER SRC-2000(S) controller's OpticalMotionCapture plugin.
//
// SEER_Model.json's disabled "optical_motion_capture" device entry expects,
// by default: ip=<this host>, port=3883 (VRPN_DEFAULT_LISTEN_PORT_NO, so no
// need to override it), track_name="Rigid0", update_frequency=20 (Hz).
//
// MCLoc fuses this pose through a real EKF with Mahalanobis gating and
// velocity/rotation-rate outlier clamping (see investigation notes) -- a
// sudden teleport is likely to be rejected. This demo therefore reports a
// slow, smooth, continuously-moving pose (a gentle circle) rather than a
// static or jumping one, so it has the best chance of being accepted as a
// genuine, physically-plausible correction.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <quat.h>
#include <vrpn_Connection.h>
#include <vrpn_Tracker.h>

int main(int argc, char **argv)
{
    const char *trackerName = "Rigid0";
    double updateHz = 20.0;
    double radiusMeters = 0.5;
    double revolutionSeconds = 60.0;

    if (argc > 1) { trackerName = argv[1]; }
    if (argc > 2) { updateHz = atof(argv[2]); }
    if (argc > 3) { radiusMeters = atof(argv[3]); }
    if (argc > 4) { revolutionSeconds = atof(argv[4]); }

    // Binds to vrpn_DEFAULT_LISTEN_PORT_NO (3883) unless overridden -- this
    // already matches the model config's default "port" value.
    vrpn_Connection *connection = vrpn_create_server_connection();
    vrpn_Tracker_Server *tracker =
        new vrpn_Tracker_Server(trackerName, connection);

    fprintf(stderr,
            "seer_localization_server: tracker \"%s\" at %.1f Hz, "
            "radius %.2fm, period %.1fs, port %d\n",
            trackerName, updateHz, radiusMeters, revolutionSeconds,
            vrpn_DEFAULT_LISTEN_PORT_NO);

    struct timeval start;
    vrpn_gettimeofday(&start, NULL);

    const double periodSeconds = 1.0 / updateHz;
    const double angularRate = 2.0 * M_PI / revolutionSeconds;

    while (1) {
        struct timeval now;
        vrpn_gettimeofday(&now, NULL);
        double elapsed = vrpn_TimevalDurationSeconds(now, start);

        double theta = angularRate * elapsed;

        // Planar pose: slow circle in the XY plane, heading held tangent
        // to the direction of travel. z/roll/pitch stay at 0, matching a
        // ground robot with no additional mounting offset configured.
        vrpn_float64 pos[3];
        pos[0] = radiusMeters * cos(theta);
        pos[1] = radiusMeters * sin(theta);
        pos[2] = 0.0;

        double yaw = theta + M_PI / 2.0;

        // VRPN/Quatlib quaternion order is (x, y, z, w).
        q_type quat;
        q_from_euler(quat, yaw, 0.0, 0.0);

        int res = tracker->report_pose(0, now, pos, quat);
        printf("report_pose() - X=%f,Y=%f,w=%f res: %d\n", pos[0], pos[1], yaw, res);
        tracker->mainloop();
        connection->mainloop();

        vrpn_SleepMsecs(periodSeconds * 1000.0);
    }

    // Unreachable with the current infinite loop, kept for symmetry with
    // the other VRPN example servers.
    delete tracker;
    delete connection;
    return 0;
}
