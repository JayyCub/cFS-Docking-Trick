/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (SimLink lock-step bridge; see simlink_bridge.hh.)
*******************************************************************************/

#include "../include/simlink_bridge.hh"

/* The cFS ICD header, compiled unchanged (common_types.h comes from ../shim). */
#include "simlink_icd.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

/* The Draco model's thruster arrays are the wire's thruster arrays. */
static_assert(SIMLINK_NUM_THRUSTERS == RPOD_RCS_MAX_THRUSTERS, "thruster count mismatch");

namespace rpod
{

using Clock = std::chrono::steady_clock;

static double ms_since(Clock::time_point t0)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

SimLinkBridge::SimLinkBridge()
    : enabled(1),
      cfs_host("127.0.0.1"),
      cfs_port(5005),
      listen_port(5006),
      timeout_ms(500.0),
      resync_wait_ms(50.0),
      hold_until_cfs(1),
      hold_max_s(1800.0),
      verbose(1),
      mech_flags(0),
      seq(0),
      engaged(0),
      gnc_phase(0),
      release_cmd(0),
      tx_frames(0),
      rx_frames(0),
      rx_bad(0),
      rx_stale(0),
      timeouts(0),
      last_rtt_ms(0.0),
      release_frames(0),
      sock(-1),
      cfs_addr(0)
{
    for(int i = 0; i < 3; ++i)
    {
        thc[i] = rhc[i] = 0.0;
    }
    for(int i = 0; i < RPOD_RCS_MAX_THRUSTERS; ++i)
    {
        on_time_s[i] = 0.0;
    }
}

SimLinkBridge::~SimLinkBridge()
{
    shutdown();
}

void SimLinkBridge::initialize()
{
    /* Line-buffer stdout so the models' state-change messages (lock-step
    ** engaged / lost, docking mechanism) reach a redirected log as they
    ** happen and are not lost if the process is killed. */
    std::fflush(stdout);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    if(!enabled)
    {
        return;
    }
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if(sock < 0)
    {
        std::perror("SimLinkBridge: socket");
        enabled = 0;
        return;
    }
    int one = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(static_cast<uint16_t>(listen_port));
    if(bind(sock, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0)
    {
        std::fprintf(stderr, "SimLinkBridge: cannot bind UDP %d: %s\n", listen_port, std::strerror(errno));
        close(sock);
        sock = -1;
        enabled = 0;
        return;
    }
    fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);

    /* Resolve the cFS host once, not inside the lock-step every cycle (a
    ** host name could mean a DNS lookup). If it does not resolve yet (a
    ** container still starting), send_state keeps trying. */
    resolve_host();

    if(verbose)
    {
        std::printf("SimLinkBridge: SIM_STATE -> %s:%d, THRUSTER_CMD <- :%d (SimLink v%u)\n",
                    cfs_host.c_str(),
                    cfs_port,
                    listen_port,
                    SIMLINK_VERSION);
    }
}

void SimLinkBridge::shutdown()
{
    if(sock >= 0)
    {
        close(sock);
        sock = -1;
    }
}

bool SimLinkBridge::resolve_host()
{
    /* cfs_host can still be changed from the input file or variable server;
    ** a new name is resolved on its next use. */
    if(!resolved_host.empty() && resolved_host == cfs_host)
    {
        return true;
    }
    in_addr a{};
    if(inet_pton(AF_INET, cfs_host.c_str(), &a) != 1)
    {
        addrinfo hints{}, *res = nullptr;
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        if(getaddrinfo(cfs_host.c_str(), nullptr, &hints, &res) != 0 || !res)
        {
            std::fprintf(stderr, "SimLinkBridge: cannot resolve %s\n", cfs_host.c_str());
            return false;
        }
        a = reinterpret_cast<sockaddr_in *>(res->ai_addr)->sin_addr;
        freeaddrinfo(res);
    }
    cfs_addr = a.s_addr;
    resolved_host = cfs_host;
    return true;
}

static void put_header(uint8 * buf, uint16 type, uint32 seq, uint32 len, double t)
{
    SIMLINK_Header_t h;
    h.Sync = SIMLINK_SYNC_WORD;
    h.Version = SIMLINK_VERSION;
    h.Type = type;
    h.Seq = seq;
    h.Length = len;
    h.SimTime_s = t;
    std::memcpy(buf, &h, sizeof(h));
}

bool SimLinkBridge::send_state(double t, double cycle_dt, const ChaserSensors & s)
{
    SIMLINK_SimState_t p;
    std::memset(&p, 0, sizeof(p));
    p.CycleDt_s = static_cast<float>(cycle_dt);
    p.SensorValid = s.valid;
    for(int i = 0; i < 3; ++i)
    {
        p.GyroRate_B[i] = static_cast<float>(s.gyro_B[i]);
        p.DeltaV_B[i] = static_cast<float>(s.dv_B[i]);
        p.Thc[i] = static_cast<float>(thc[i]);
        p.Rhc[i] = static_cast<float>(rhc[i]);
        p.GpsPos_I[i] = s.gps_pos_I[i];
        p.GpsVel_I[i] = s.gps_vel_I[i];
        p.IssPos_I[i] = s.iss_pos_I[i];
        p.IssVel_I[i] = s.iss_vel_I[i];
    }
    for(int i = 0; i < 4; ++i)
    {
        p.StQuat[i] = static_cast<float>(s.st_q_I_B[i]);
        p.RpsQuat[i] = static_cast<float>(s.rps_q_S_TP[i]);
        p.IssQuat[i] = static_cast<float>(s.iss_q_I_T[i]);
    }
    p.RpsRange_m = static_cast<float>(s.rps_range);
    p.RpsAz_rad = static_cast<float>(s.rps_az);
    p.RpsEl_rad = static_cast<float>(s.rps_el);
    p.MechFlags = mech_flags;
    p.GpsTime_s = s.gps_time;
    p.IssTime_s = s.iss_time;
    for(int f = 0; f < SIMLINK_CAM_FEATURES; ++f)
    {
        p.CamXY[f][0] = static_cast<float>(s.cam_xy[f][0]);
        p.CamXY[f][1] = static_cast<float>(s.cam_xy[f][1]);
    }
    p.CamMask = s.cam_mask;

    uint8 buf[SIMLINK_SIM_STATE_FRAME_BYTES];
    const uint32 len = static_cast<uint32>(sizeof(buf));
    put_header(buf, SIMLINK_TYPE_SIM_STATE, seq, len, t);
    std::memcpy(buf + sizeof(SIMLINK_Header_t), &p, sizeof(p));
    SIMLINK_Trailer_t tr;
    tr.Crc = SIMLINK_Crc16(buf, len - sizeof(SIMLINK_Trailer_t));
    tr.Spare = 0;
    std::memcpy(buf + len - sizeof(tr), &tr, sizeof(tr));

    if(!resolve_host())
    {
        return false;
    }
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(static_cast<uint16_t>(cfs_port));
    dst.sin_addr.s_addr = cfs_addr;
    const ssize_t n = sendto(sock, buf, len, 0, reinterpret_cast<sockaddr *>(&dst), sizeof(dst));
    if(n != static_cast<ssize_t>(len))
    {
        return false;
    }
    ++tx_frames;
    return true;
}

bool SimLinkBridge::await_command(double t, double wait_ms, DracoRcs & rcs)
{
    const Clock::time_point t0 = Clock::now();
    for(;;)
    {
        const double left = wait_ms - ms_since(t0);
        if(left <= 0.0)
        {
            return false;
        }
        pollfd pfd{sock, POLLIN, 0};
        const int pr = poll(&pfd, 1, static_cast<int>(std::ceil(left)));
        if(pr <= 0)
        {
            continue; // timeout (loop re-checks) or EINTR
        }
        uint8 buf[SIMLINK_MAX_FRAME_BYTES];
        for(;;)
        {
            const ssize_t n = recv(sock, buf, sizeof(buf), 0);
            if(n < 0)
            {
                break; // drained
            }
            SIMLINK_Header_t h;
            if(static_cast<size_t>(n) < sizeof(h) + sizeof(SIMLINK_Trailer_t))
            {
                ++rx_bad;
                continue;
            }
            std::memcpy(&h, buf, sizeof(h));
            SIMLINK_Trailer_t tr;
            std::memcpy(&tr, buf + n - sizeof(tr), sizeof(tr));
            if(h.Sync != SIMLINK_SYNC_WORD || h.Version != SIMLINK_VERSION || h.Type != SIMLINK_TYPE_THRUSTER_CMD ||
               h.Length != static_cast<uint32>(n) || h.Length != SIMLINK_THRUSTER_CMD_FRAME_BYTES ||
               tr.Crc != SIMLINK_Crc16(buf, h.Length - sizeof(tr)))
            {
                ++rx_bad;
                continue;
            }
            if(h.Seq != seq)
            {
                ++rx_stale;
                continue;
            }
            SIMLINK_ThrusterCmd_t c;
            std::memcpy(&c, buf + sizeof(h), sizeof(c));
            double on[RPOD_RCS_MAX_THRUSTERS];
            const uint32 nthr = (c.NumThrusters < SIMLINK_NUM_THRUSTERS) ? c.NumThrusters : SIMLINK_NUM_THRUSTERS;
            for(uint32 i = 0; i < SIMLINK_NUM_THRUSTERS; ++i)
            {
                on[i] = (i < nthr) ? static_cast<double>(c.OnTime_s[i]) : 0.0;
                on_time_s[i] = on[i];
            }
            gnc_phase = c.GncPhase;
            release_frames = (c.MechCmd & SIMLINK_MECH_CMD_RELEASE) ? release_frames + 1 : 0;
            release_cmd = (release_frames >= SIMLINK_RELEASE_FRAMES) ? 1 : 0;
            rcs.isolate(c.IsolMask, t);
            rcs.command(on, t);
            ++rx_frames;
            last_rtt_ms = ms_since(t0);
            return true;
        }
    }
}

void SimLinkBridge::cycle(double t, double cycle_dt, const ChaserSensors & sensors, DracoRcs & rcs)
{
    if(!enabled || sock < 0)
    {
        return;
    }
    ++seq;

    /* Start-up hold: resend the first frame until cFS answers, so the vehicle
    ** doesn't drift off its start pose before flight software is running. */
    if(hold_until_cfs && rx_frames == 0)
    {
        const Clock::time_point t0 = Clock::now();
        double next_note = 5.0;
        if(verbose)
        {
            std::printf("SimLinkBridge: holding at t=%.3f until cFS answers...\n", t);
            std::fflush(stdout);
        }
        while(ms_since(t0) < hold_max_s * 1000.0)
        {
            send_state(t, cycle_dt, sensors);
            if(await_command(t, 250.0, rcs))
            {
                engaged = 1;
                if(verbose)
                {
                    std::printf("SimLinkBridge: cFS answered, lock-step engaged\n");
                    std::fflush(stdout);
                }
                return;
            }
            if(verbose && ms_since(t0) / 1000.0 > next_note)
            {
                std::printf("SimLinkBridge: still waiting for cFS (%.0f s)\n", next_note);
                std::fflush(stdout);
                next_note += 5.0;
            }
        }
        std::fprintf(stderr, "SimLinkBridge: cFS never answered; free-running\n");
        hold_until_cfs = 0;
    }

    if(!send_state(t, cycle_dt, sensors))
    {
        return;
    }
    const bool got = await_command(t, engaged ? timeout_ms : resync_wait_ms, rcs);
    if(got && !engaged)
    {
        engaged = 1;
        if(verbose)
        {
            std::printf("SimLinkBridge: t=%.3f lock-step re-engaged\n", t);
        }
    }
    else if(!got && engaged)
    {
        engaged = 0;
        ++timeouts;
        rcs.close_all(t);
        release_frames = 0;
        release_cmd = 0;
        if(verbose)
        {
            std::printf("SimLinkBridge: t=%.3f no answer to Seq %u in %.0f ms; free-running\n", t, seq, timeout_ms);
        }
    }
}

} // namespace rpod
