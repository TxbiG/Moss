#include "x11_platform.h"

#include <linux/joystick.h>
#include <X11/cursorfont.h>
#include <X11/Xmd.h>
#include <poll.h>


#define Font X11Font
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#undef Font

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <errno.h>
#include <assert.h>


#ifdef MOSS_GRAPHICS_VULKAN
#include <vulkan/vulkan.h>
VkInstance m_instance = VK_NULL_HANDLE;
VkSurfaceKHR m_surface = VK_NULL_HANDLE;
#endif // MOSS_GRAPHICS_VULKAN

libraryX11 x11;

static Moss_FramebufferResizeCallback g_framebufferResizeCallback = NULL;
static Moss_WindowSizeCallback g_windowSizeCallback = NULL;
static Moss_WindowPositionCallback g_windowPositionCallback = NULL;
static Moss_WindowFocusCallback g_windowFocusCallback = NULL;
static Moss_WindowContentScaleCallback g_windowContentScaleCallback = NULL;
static Moss_WindowResizeCallback g_windowResizeCallback = NULL;

static Moss_InputState io{};
static int pads_fd[4] = { -1, -1, -1, -1 };

Moss_Window* Moss_CreateWindow(const char* title, int width, int height, Moss_Monitor* monitor, Moss_Window* share) {

    Moss_Window* window = new (std::nothrow) Moss_Window{};
    if (!window) { return nullptr; }

    XSetWindowAttributes swa = {0};
    swa.event_mask = ExposureMask | KeyPressMask | KeyReleaseMask | ButtonPressMask | ButtonReleaseMask | StructureNotifyMask;

#ifdef MOSS_GRAPHICS_OPENGL
    int fbcount = 0;
    int attribs[] = {
        GLX_X_RENDERABLE, True,
        GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT,
        GLX_RENDER_TYPE, GLX_RGBA_BIT,
        GLX_X_VISUAL_TYPE, GLX_TRUE_COLOR,
        GLX_RED_SIZE, 8,
        GLX_GREEN_SIZE, 8,
        GLX_BLUE_SIZE, 8,
        GLX_ALPHA_SIZE, 8,
        GLX_DEPTH_SIZE, 24,
        GLX_STENCIL_SIZE, 8,
        GLX_DOUBLEBUFFER, True,
        None
    };

    GLXFBConfig* fbc = x11.glx.ChooseFBConfig(x11.display, x11.screen, attribs, &fbcount);
    if (!fbc || fbcount == 0) { 
        if (fbc) XFree(fbc);
        delete window;
        return nullptr; 
    }

    GLXFBConfig chosenFbc = fbc[0];
    XFree(fbc); // Free the array immediately so it never leaks!

    window->visual = x11.glx.GetVisualFromFBConfig(x11.display, chosenFbc);
    if (!window->visual) { 
        delete window;
        return nullptr;
    }

    window->colormap = XCreateColormap(x11.display, x11.root, window->visual->visual, AllocNone);
    swa.colormap = window->colormap;

    window->handle = XCreateWindow(x11.display, x11.root, 0, 0, width, height, 0, window->visual->depth, InputOutput, window->visual->visual, CWColormap | CWEventMask, &swa);
    if (!window->handle) { 
        Moss_TerminateWindow(window);
        return nullptr; 
    }

    window->glxWindow = x11.glx.CreateWindow(x11.display, chosenFbc, window->handle, NULL);
    if (!window->glxWindow) { 
        Moss_TerminateWindow(window);
        return nullptr;
     }

    int contextAttribs[] = {
        GLX_CONTEXT_MAJOR_VERSION_ARB, 4,
        GLX_CONTEXT_MINOR_VERSION_ARB, 3,
        GLX_CONTEXT_PROFILE_MASK_ARB, GLX_CONTEXT_CORE_PROFILE_BIT_ARB,
        None
    };

    window->glxContext = x11.glx.CreateContextAttribsARB(x11.display, chosenFbc, share ? share->glxContext : NULL, True, contextAttribs);
    if (!window->glxContext) {
        Moss_TerminateWindow(window);
        return nullptr;
    }

    x11.glx.MakeCurrent(x11.display, window->glxWindow, window->glxContext);
#endif // MOSS_GRAPHICS_OPENGL

#ifdef MOSS_GRAPHICS_VULKAN
    // Vulkan uses a standard X11 window with the default visual/depth
    Visual* defaultVisual = DefaultVisual(x11.display, x11.screen);
    int defaultDepth = DefaultDepth(x11.display, x11.screen);

    window->colormap = XCreateColormap(x11.display, x11.root, defaultVisual, AllocNone);
    swa.colormap = window->colormap;

    window->handle = XCreateWindow(x11.display, x11.root, 0, 0, width, height, 0, defaultDepth, InputOutput, defaultVisual, CWColormap | CWEventMask, &swa);
    if (!window->handle) {
        Moss_TerminateWindow(window);
        return nullptr;
    }
    // Later, pass x11.display and window->handle to vkCreateXlibSurfaceKHR
#endif // MOSS_GRAPHICS_VULKAN

    // Shared X11 setup for both OpenGL and Vulkan
    XStoreName(x11.display, window->handle, title);

    x11.WM_DELETE_WINDOW = XInternAtom(x11.display, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(x11.display, window->handle, &x11.WM_DELETE_WINDOW, 1);

    XMapWindow(x11.display, window->handle);
    XFlush(x11.display);
    
    window->width = width;
    window->height = height;
    //window->monitor = monitor;
    //window->share = share;
    
    return window;
}


void Moss_TerminateWindow(Moss_Window* window) {
    if (!window) { return; }

#ifdef MOSS_GRAPHICS_OPENGL
    if (window->glxContext) {
        glXMakeCurrent(window->display, None, NULL);
        glXDestroyContext(window->display, window->glxContext);
        window->glxContext = NULL;
    }

    if (window->glxWindow) {
        glXDestroyWindow(x11.display, window->glxWindow);
        window->glxWindow = 0;
    }
#endif // MOSS_GRAPHICS_OPENGL

    if (window->handle) {
        XDestroyWindow(x11.display, window->handle);
        window->handle = 0;
    } 

    XFlush(x11.display);
    delete window;
}

bool Moss_ShouldWindowClose(Moss_Window* window) { return window ? window->shouldClose : true; }












void Moss_PollGamepads()
{
    struct js_event e;

    for (int i = 0; i < 4; i++) {
        if (pads_fd[i] == -1) continue;

        while (read(pads_fd[i], &e, sizeof(e)) > 0) {
            switch (e.type & ~JS_EVENT_INIT) {

                case JS_EVENT_BUTTON:
                    io.pads[i].buttons[e.number] = (e.value ? 1 : 0);
                    break;

                case JS_EVENT_AXIS:
                    io.pads[i].axes[e.number] = e.value / 32767.0f;
                    break;
            }
        }
    }
}

void Moss_PollEvents(void) {
    memcpy(io.keys_prev, io.keys, sizeof(io.keys));
    memcpy(io.mouse_buttons_prev, io.mouse_buttons, sizeof(io.mouse_buttons));


    while (XPending(x11.display)) {
        XEvent e;
        XNextEvent(x11.display, &e);

        switch (e.type) {

            case KeyPress:
            case KeyRelease: {
                KeySym sym = XLookupKeysym(&e.xkey, 0);
                bool pressed = (e.type == KeyPress);
                if (sym < 256)
                    io.keys[sym] = pressed;
            } break;

            case ButtonPress:
            case ButtonRelease: {
                bool pressed = (e.type == ButtonPress);

                switch (e.xbutton.button) {
                    case Button1: io.mouse_buttons[0] = pressed; break;
                    case Button2: io.mouse_buttons[1] = pressed; break;
                    case Button3: io.mouse_buttons[2] = pressed; break;

                    case Button4: if (pressed) io.mouse_scroll = +1; break;
                    case Button5: if (pressed) io.mouse_scroll = -1; break;
                }
            } break;

            case MotionNotify:
                io.mouse_x = e.xmotion.x;
                io.mouse_y = e.xmotion.y;
                break;
        }
    }

    Moss_PollGamepads();
}

typedef struct {
    int x, y, w, h;
    const char* label;
    int code;
} Moss_Button;

static bool point_in_rect(int px, int py, Moss_Button* b)
{
    return px >= b->x && px <= b->x + b->w &&
           py >= b->y && py <= b->y + b->h;
}

bool Moss_CreateMessageBox(const char* title,
                           const char* message,
                           Moss_MessageBoxFlags flags,
                           Moss_Window* ownerWindow)
{
    Display* dpy = XOpenDisplay(NULL);
    if (!dpy) return false;

    int screen = DefaultScreen(dpy);
    Window root = RootWindow(dpy, screen);

    int win_w = 360;
    int win_h = 160;

    Window win = XCreateSimpleWindow(
        dpy, root,
        300, 300,
        win_w, win_h,
        1,
        BlackPixel(dpy, screen),
        WhitePixel(dpy, screen)
    );

    XSelectInput(dpy, win, ExposureMask | ButtonPressMask);
    XStoreName(dpy, win, title);

    Atom deleteAtom = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &deleteAtom, 1);

    XMapWindow(dpy, win);

    // ----------------------------------------------------
    // Create buttons based on messagebox flag
    // ----------------------------------------------------
    Moss_Button buttons[3];
    int buttonCount = 0;

    auto add_btn = [&](const char* text, int code) {
        buttons[buttonCount].label = text;
        buttons[buttonCount].code  = code;
        buttonCount++;
    };

    switch (flags)
    {
        case Moss_MessageBoxFlags::ABORT_ENTRY_IGNORE:
            add_btn("Abort",   1);
            add_btn("Retry",   2);
            add_btn("Ignore",  3);
            break;

        case Moss_MessageBoxFlags::CANCEL_TRY_CONTINUE:
            add_btn("Cancel",    1);
            add_btn("Try Again", 2);
            add_btn("Continue",  3);
            break;

        case Moss_MessageBoxFlags::OK:
            add_btn("OK", 1);
            break;

        case Moss_MessageBoxFlags::OK_CANCEL:
            add_btn("OK",     1);
            add_btn("Cancel", 2);
            break;

        case Moss_MessageBoxFlags::RETRY_CANCEL:
            add_btn("Retry",  1);
            add_btn("Cancel", 2);
            break;

        case Moss_MessageBoxFlags::YES_NO:
            add_btn("Yes", 1);
            add_btn("No",  2);
            break;

        case Moss_MessageBoxFlags::YES_NO_CANCEL:
            add_btn("Yes",    1);
            add_btn("No",     2);
            add_btn("Cancel", 3);
            break;

        case Moss_MessageBoxFlags::HELP:
            add_btn("Help", 1);
            break;

        default:
            add_btn("OK", 1);
            break;
    }

    // Button placement
    int btn_w = 90;
    int btn_h = 30;
    int spacing = 10;

    int total_btn_w = buttonCount * btn_w + (buttonCount - 1) * spacing;
    int start_x = (win_w - total_btn_w) / 2;

    for (int i = 0; i < buttonCount; i++)
    {
        buttons[i].x = start_x + i * (btn_w + spacing);
        buttons[i].y = win_h - btn_h - 20;
        buttons[i].w = btn_w;
        buttons[i].h = btn_h;
    }

    // ----------------------------------------------------
    // Message box loop
    // ----------------------------------------------------
    int returnCode = 0;

    XEvent ev;
    GC gc = XCreateGC(dpy, win, 0, NULL);

    while (true)
    {
        XNextEvent(dpy, &ev);

        if (ev.type == Expose)
        {
            // Draw message
            XDrawString(dpy, win, gc, 20, 40, message, strlen(message));

            // Draw buttons
            for (int i = 0; i < buttonCount; i++)
            {
                Moss_Button* b = &buttons[i];

                XDrawRectangle(dpy, win, gc, b->x, b->y, b->w, b->h);

                int text_x = b->x + 10;
                int text_y = b->y + b->h / 2 + 5;

                XDrawString(dpy, win, gc, text_x, text_y,
                            b->label, strlen(b->label));
            }
        }

        else if (ev.type == ButtonPress)
        {
            int mx = ev.xbutton.x;
            int my = ev.xbutton.y;

            for (int i = 0; i < buttonCount; i++)
            {
                if (point_in_rect(mx, my, &buttons[i]))
                {
                    returnCode = buttons[i].code;
                    goto done;
                }
            }
        }

        else if (ev.type == ClientMessage)
        {
            if ((Atom)ev.xclient.data.l[0] == deleteAtom)
            {
                returnCode = 0;
                break;
            }
        }
    }

done:
    XFreeGC(dpy, gc);
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);

    // ----------------------------------------------------
    // Convert return code into boolean
    // ----------------------------------------------------
    switch (flags)
    {
        case Moss_MessageBoxFlags::OK:
            return true;

        case Moss_MessageBoxFlags::OK_CANCEL:
            return (returnCode == 1);

        case Moss_MessageBoxFlags::YES_NO:
            return (returnCode == 1); // Yes

        case Moss_MessageBoxFlags::RETRY_CANCEL:
            return (returnCode == 1); // Retry

        case Moss_MessageBoxFlags::CANCEL_TRY_CONTINUE:
            return (returnCode == 3); // Continue

        case Moss_MessageBoxFlags::ABORT_ENTRY_IGNORE:
            return (returnCode == 2); // Retry

        case Moss_MessageBoxFlags::YES_NO_CANCEL:
            return (returnCode == 1); // Yes

        default:
            return true;
    }
}


void Moss_SetWindowTitle(Moss_Window* window, const char* title) {}
void Moss_SetWindowIcon(Moss_Window* window, Moss_Image image) {}
void Moss_CloseWindow(Moss_Window* window) {}

void Moss_SetFramebufferResizeCallback(Moss_FramebufferResizeCallback callback) { g_framebufferResizeCallback = callback; }
void Moss_SetWindowSizeCallback(Moss_WindowSizeCallback callback) { g_windowSizeCallback = callback; }
void Moss_SetWindowResizeCallback(Moss_WindowResizeCallback callback) { g_windowResizeCallback = callback; }
void Moss_SetWindowPositionCallback(Moss_WindowPositionCallback callback) { g_windowPositionCallback = callback; }
void Moss_SetWindowFocusCallback(Moss_WindowFocusCallback callback) { g_windowFocusCallback = callback; }
void Moss_SetWindowContentScaleCallback(Moss_WindowContentScaleCallback callback) { g_windowContentScaleCallback = callback; }


#ifdef MOSS_GRAPHICS_OPENGL
void Moss_MakeContextCurrent(Moss_Window* window) {
    if (!window) { glXMakeCurrent(x11.display, None, NULL); return; }
    glXMakeCurrent(x11.display, window->glxWindow, window->glxContext);
}

void Moss_SwapBuffers(Moss_Window* window) { x11.glx.SwapBuffers(x11.display, window->glxWindow); }

void Moss_SwapBuffersInterval(int interval) {
    // Try GLX EXT_swap_control
    if (glXSwapIntervalEXT) {
        glXSwapIntervalEXT(x11.display, DefaultRootWindow(x11.display), interval);
        return;
    }

    // Try GLX MESA_swap_control
    if (glXSwapIntervalMESA) {
        glXSwapIntervalMESA(interval);
        return;
    }

    // Try GLX SGI_swap_control
    if (glXSwapIntervalSGI) {
        glXSwapIntervalSGI(interval);
        return;
    }
}

void* Moss_GetProcAddress(const char* procname) {
    // Try GLX function loader
    void* p = (void*)glXGetProcAddressARB((const GLubyte*)procname);
    if (p) return p;

    // Fallback to dlsym
    void* handle = dlopen(NULL, RTLD_LAZY);
    if (handle) {
        p = dlsym(handle, procname);
        dlclose(handle);
    }

    return p;
}
#endif // MOSS_GRAPHICS_OPENGL

#ifdef MOSS_GRAPHICS_VULKAN

#include <dlfcn.h>
#include <vulkan/vulkan.h>
#include <vulkan/vulkan_xlib.h>

// Vulkan loader state
static void* vulkanLib = nullptr;
static PFN_vkGetInstanceProcAddr g_vkGetInstanceProcAddr = nullptr;

void Moss_InitVulkanLoader(PFN_vkGetInstanceProcAddr loader) {
    if (loader)
        g_vkGetInstanceProcAddr = loader;
}

void Moss_ShutdownVulkanLoader() {
    g_vkGetInstanceProcAddr = nullptr;

    if (vulkanLib) {
        dlclose(vulkanLib);
        vulkanLib = nullptr;
    }
}

VkResult Moss_CreateWindowSurface(Moss_Window* window, VkInstance instance, const VkAllocationCallbacks* allocator, VkSurfaceKHR* surface) {
    if (!window || !surface)
        return VK_ERROR_INITIALIZATION_FAILED;

    VkXlibSurfaceCreateInfoKHR surfaceCreateInfo = {};
    surfaceCreateInfo.sType = VK_STRUCTURE_TYPE_XLIB_SURFACE_CREATE_INFO_KHR;
    surfaceCreateInfo.dpy = x11.display;
    surfaceCreateInfo.window = window->handle;

    return vkCreateXlibSurfaceKHR(instance, &surfaceCreateInfo, allocator, surface);
}

int Moss_VulkanSupported(void) {
    if (vulkanLib && g_vkGetInstanceProcAddr)
        return 1;

    vulkanLib = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);

    if (!vulkanLib)
        return 0;

    g_vkGetInstanceProcAddr = reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(vulkanLib, "vkGetInstanceProcAddr"));

    if (!g_vkGetInstanceProcAddr) {
        dlclose(vulkanLib);
        vulkanLib = nullptr;
        return 0;
    }

    return 1;
}

void* Moss_GetInstanceProcAddress(VkInstance instance, const char* procname) {
    if (!g_vkGetInstanceProcAddr || !procname)
        return nullptr;

    return reinterpret_cast<void*>(g_vkGetInstanceProcAddr(instance, procname));
}

const char** Moss_GetRequiredInstanceExtensions(uint32_t* count) {
    static const char* extensions[] = {
        VK_KHR_SURFACE_EXTENSION_NAME,
        VK_KHR_XLIB_SURFACE_EXTENSION_NAME
    };

    if (count)
        *count = 2;

    return extensions;
}

int Moss_GetPhysicalDevicePresentationSupport(Moss_Window& window, VkPhysicalDevice device, uint32_t queueFamily) {
    return vkGetPhysicalDeviceXlibPresentationSupportKHR(device, queueFamily, x11.display, DefaultVisual(x11.display, x11.screen)->visualid);
}

#endif // MOSS_GRAPHICS_VULKAN