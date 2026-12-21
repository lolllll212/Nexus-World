/*
 * win32_gl_viewer.c -- optional read-only SHM voxel viewer (never linked
 * into the core library). Pure Win32 + OpenGL (compatibility profile),
 * zero extra dependencies. Attaches to the nexus_shm snapshot segment a
 * simulation worker publishes and renders the 16^3 occupancy cube as
 * wireframe boxes at display rate without touching sim threads.
 *
 * Build (Windows):  cmake -S . -B build -DNEXUS_VIEWER=ON
 * Usage:            nexus_viewer.exe [shm_name] [--snapshot-only]
 *   --snapshot-only prints one snapshot summary and exits (CI-friendly).
 */
#ifdef _WIN32
#include <windows.h>
#include <gl/GL.h>
#include "nexus_shm.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static HGLRC g_gl;
static HWND g_hwnd;

static void draw_cube(float cx, float cy, float cz, float s)
{
    float h = s * 0.5f;
    static const int edges[12][2][3] = {
        {{-1,-1,-1},{1,-1,-1}},{{1,-1,-1},{1,-1,1}},
        {{1,-1,1},{-1,-1,1}},{{-1,-1,1},{-1,-1,-1}},
        {{-1,1,-1},{1,1,-1}},{{1,1,-1},{1,1,1}},
        {{1,1,1},{-1,1,1}},{{-1,1,1},{-1,1,-1}},
        {{-1,-1,-1},{-1,1,-1}},{{1,-1,-1},{1,1,-1}},
        {{1,-1,1},{1,1,1}},{{-1,-1,1},{-1,1,1}}
    };
    int i, k;
    glBegin(GL_LINES);
    for (i = 0; i < 12; i++) {
        for (k = 0; k < 2; k++) {
            glVertex3f(cx + edges[i][k][0] * h,
                       cy + edges[i][k][1] * h,
                       cz + edges[i][k][2] * h);
        }
    }
    glEnd();
}

static void render(const NexusShmSnapshot *snap, float angle)
{
    uint32_t w;
    int b;
    glClearColor(0.05f, 0.06f, 0.09f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-13.0, 13.0, -13.0, 13.0, -60.0, 60.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(0.0f, 0.0f, -22.0f);
    glRotatef(62.0f, 1.0f, 0.0f, 0.0f);
    glRotatef(angle, 0.0f, 1.0f, 0.0f);
    glTranslatef(-8.0f, -8.0f, -8.0f);
    glColor3f(0.35f, 0.75f, 0.9f);
    if (snap) {
        for (w = 0; w < 64; w++) {
            uint64_t word = snap->occ[w];
            if (!word) continue;
            for (b = 0; b < 64; b++) {
                uint32_t idx;
                float lx, ly, lz;
                if (!(word & (1ULL << b))) continue;
                idx = w * 64u + (uint32_t)b;
                lx = (float)(idx & 15u);
                ly = (float)((idx >> 4) & 15u);
                lz = (float)((idx >> 8) & 15u);
                draw_cube(lx + 0.5f, ly + 0.5f, lz + 0.5f, 0.92f);
            }
        }
    }
    /* agent marker at cube centre */
    glColor3f(1.0f, 0.35f, 0.25f);
    draw_cube(8.0f, 8.0f, 8.0f, 1.4f);
    glFlush();
}

static LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp)
{
    switch (msg) {
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    case WM_SIZE:
        glViewport(0, 0, (GLsizei)LOWORD(lp), (GLsizei)HIWORD(lp));
        return 0;
    default:
        return DefWindowProcA(hwnd, msg, wp, lp);
    }
}

static int setup_pixel_format(HDC dc)
{
    PIXELFORMATDESCRIPTOR pfd;
    int fmt;
    memset(&pfd, 0, sizeof(pfd));
    pfd.nSize = (WORD)sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    fmt = ChoosePixelFormat(dc, &pfd);
    if (!fmt) return 0;
    return SetPixelFormat(dc, fmt, &pfd) ? 1 : 0;
}

int WINAPI WinMain(HINSTANCE inst, HINSTANCE prev, LPSTR cmdline, int show)
{
    const char *shm_name = "nexus_world_snap";
    const char *snap_only_flag = "--snapshot-only";
    int snapshot_only = 0;
    NexusShm *shm;
    WNDCLASSA wc;
    MSG msg;
    float angle = 0.0f;
    (void)prev;
    if (cmdline && strstr(cmdline, snap_only_flag)) snapshot_only = 1;
    shm = nexus_shm_open(shm_name, 0);
    if (!shm) shm = nexus_shm_open(shm_name, 1);
    if (!shm) {
        MessageBoxA(NULL, "Could not open the nexus_world SHM segment.\n"
                          "Start a simulation worker publishing snapshots first.",
                    "nexus_viewer", MB_OK | MB_ICONWARNING);
        return 1;
    }
    if (snapshot_only) {
        NexusShmSnapshot snap;
        uint32_t w;
        unsigned long long pop = 0;
        if (nexus_shm_read(shm, &snap) == 0) {
            for (w = 0; w < 64; w++) {
                uint64_t v = snap.occ[w];
                while (v) { pop += (unsigned long long)(v & 1ULL); v >>= 1; }
            }
            printf("tick=%llu hash=%016llx occupied=%llu\n",
                   (unsigned long long)snap.tick,
                   (unsigned long long)snap.state_hash, pop);
        } else {
            printf("no snapshot published yet\n");
        }
        nexus_shm_close(shm);
        return 0;
    }
    memset(&wc, 0, sizeof(wc));
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = inst;
    wc.lpszClassName = "NexusWorldViewer";
    RegisterClassA(&wc);
    g_hwnd = CreateWindowA("NexusWorldViewer", "nexus_world viewer (SHM, read-only)",
                           WS_OVERLAPPEDWINDOW | WS_VISIBLE,
                           CW_USEDEFAULT, CW_USEDEFAULT, 960, 720,
                           NULL, NULL, inst, NULL);
    if (!g_hwnd) { nexus_shm_close(shm); return 1; }
    {
        HDC dc = GetDC(g_hwnd);
        HGLRC gl;
        if (!setup_pixel_format(dc)) { nexus_shm_close(shm); return 1; }
        gl = wglCreateContext(dc);
        if (!gl) { nexus_shm_close(shm); return 1; }
        g_gl = gl;
        wglMakeCurrent(dc, gl);
        ShowWindow(g_hwnd, show);
        while (TRUE) {
            NexusShmSnapshot snap;
            const NexusShmSnapshot *use = NULL;
            while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
                if (msg.message == WM_QUIT) goto done;
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            if (nexus_shm_read(shm, &snap) == 0) use = &snap;
            angle += 0.35f;
            if (angle > 360.0f) angle -= 360.0f;
            render(use, angle);
            SwapBuffers(dc);
            Sleep(16);
        }
done:
        wglMakeCurrent(NULL, NULL);
        wglDeleteContext(g_gl);
        ReleaseDC(g_hwnd, dc);
    }
    nexus_shm_close(shm);
    return 0;
}
#else
#include <nexus_shm.h>
#include <stdio.h>
int main(int argc, char **argv)
{
    (void)argc; (void)argv;
    printf("nexus_viewer is Windows-only (Win32 + WGL/OpenGL).\n"
           "On this platform use nexus_world_export_glb() from C/Python,\n"
           "or attach to the SHM segment with your own renderer.\n");
    return 0;
}
#endif
