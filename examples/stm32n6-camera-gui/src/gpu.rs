//! The picture on Android: the buffers of the hardware decoder as an OpenGL texture, without a
//! copy. The GPU converts their colors and scales them as it draws.

use std::ffi::{CStr, c_char, c_void};
use std::ptr::null_mut;
use std::sync::{Arc, Mutex};

use eframe::egui_glow::CallbackFn;
use eframe::glow::{self, HasContext};
use eframe::{egui, egui_glow};

use crate::mediacodec::Frame;

const TEXTURE_EXTERNAL_OES: u32 = 0x8d65;
const EGL_NATIVE_BUFFER_ANDROID: u32 = 0x3140;
const EGL_IMAGE_PRESERVED_KHR: i32 = 0x30d2;
const EGL_TRUE: i32 = 1;
const EGL_NONE: i32 = 0x3038;

type Display = *mut c_void;
type EglImage = *mut c_void;

#[link(name = "EGL")]
unsafe extern "C" {
    fn eglGetCurrentDisplay() -> Display;
    fn eglGetProcAddress(name: *const c_char) -> *const c_void;
}

/// The functions of the extensions that every Android 8 device has.
#[derive(Clone, Copy)]
struct Functions {
    client_buffer: unsafe extern "C" fn(*const c_void) -> *mut c_void,
    create_image: unsafe extern "C" fn(Display, *mut c_void, u32, *mut c_void, *const i32) -> EglImage,
    destroy_image: unsafe extern "C" fn(Display, EglImage) -> u32,
    image_to_texture: unsafe extern "C" fn(u32, EglImage),
}

impl Functions {
    fn load() -> Result<Self, String> {
        let get = |name: &CStr| {
            // Safety: a C string.
            let f = unsafe { eglGetProcAddress(name.as_ptr()) };
            if f.is_null() {
                return Err(format!("no {}", name.to_string_lossy()));
            }
            Ok(f)
        };
        // Safety: the types of these functions in the extensions.
        unsafe {
            Ok(Self {
                client_buffer: std::mem::transmute::<*const c_void, _>(get(c"eglGetNativeClientBufferANDROID")?),
                create_image: std::mem::transmute::<*const c_void, _>(get(c"eglCreateImageKHR")?),
                destroy_image: std::mem::transmute::<*const c_void, _>(get(c"eglDestroyImageKHR")?),
                image_to_texture: std::mem::transmute::<*const c_void, _>(get(c"glEGLImageTargetTexture2DOES")?),
            })
        }
    }
}

/// A frame the GPU reads.
struct Bound {
    image: EglImage,
    display: Display,
    destroy: unsafe extern "C" fn(Display, EglImage) -> u32,
    /// Goes back to the decoder after `image`.
    _frame: Frame,
}

impl Drop for Bound {
    fn drop(&mut self) {
        // Safety: from `create_image`, and destroyed once.
        unsafe { (self.destroy)(self.display, self.image) };
    }
}

struct Program {
    functions: Functions,
    program: glow::Program,
    crop: Option<glow::UniformLocation>,
    vertices: glow::VertexArray,
    _corners: glow::Buffer,
    texture: glow::Texture,
}

impl Program {
    fn new(gl: &glow::Context) -> Result<Self, String> {
        let functions = Functions::load()?;
        // Safety: on the thread of the OpenGL context.
        unsafe {
            let program = gl.create_program()?;
            for (kind, source) in [
                (
                    glow::VERTEX_SHADER,
                    // `crop` is the left, top, width and height of the picture in the texture,
                    // whose first line is the upper one.
                    "#version 100
                    attribute vec2 corner;
                    uniform vec4 crop;
                    varying highp vec2 at;
                    void main() {
                        at = crop.xy + vec2(corner.x, 1.0 - corner.y) * crop.zw;
                        gl_Position = vec4(corner * 2.0 - 1.0, 0.0, 1.0);
                    }",
                ),
                (
                    glow::FRAGMENT_SHADER,
                    "#version 100
                    #extension GL_OES_EGL_image_external : require
                    precision mediump float;
                    uniform samplerExternalOES picture;
                    varying highp vec2 at;
                    void main() {
                        gl_FragColor = vec4(texture2D(picture, at).rgb, 1.0);
                    }",
                ),
            ] {
                let shader = gl.create_shader(kind)?;
                gl.shader_source(shader, source);
                gl.compile_shader(shader);
                if !gl.get_shader_compile_status(shader) {
                    return Err(gl.get_shader_info_log(shader));
                }
                gl.attach_shader(program, shader);
                // Kept until the program is deleted.
                gl.delete_shader(shader);
            }
            gl.bind_attrib_location(program, 0, "corner");
            gl.link_program(program);
            if !gl.get_program_link_status(program) {
                return Err(gl.get_program_info_log(program));
            }

            let vertices = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vertices));
            let corners = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(corners));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &[0, 0, 1, 0, 0, 1, 1, 1], glow::STATIC_DRAW);
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 2, glow::UNSIGNED_BYTE, false, 2, 0);

            let texture = gl.create_texture()?;
            gl.bind_texture(TEXTURE_EXTERNAL_OES, Some(texture));
            for (parameter, value) in [
                (glow::TEXTURE_MIN_FILTER, glow::LINEAR),
                (glow::TEXTURE_MAG_FILTER, glow::LINEAR),
                (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
                (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
            ] {
                gl.tex_parameter_i32(TEXTURE_EXTERNAL_OES, parameter, value as i32);
            }
            Ok(Self {
                functions,
                crop: gl.get_uniform_location(program, "crop"),
                program,
                vertices,
                _corners: corners,
                texture,
            })
        }
    }

    /// Make `frame` the texture.
    fn bind(&self, gl: &glow::Context, frame: Frame) -> Result<Bound, String> {
        let buffer = frame.buffer()?;
        let f = &self.functions;
        // Safety: `Bound` keeps the buffer as long as the image.
        unsafe {
            let display = eglGetCurrentDisplay();
            let image = (f.create_image)(
                display,
                null_mut(),
                EGL_NATIVE_BUFFER_ANDROID,
                (f.client_buffer)(buffer.as_ptr() as *const c_void),
                [EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE].as_ptr(),
            );
            if image.is_null() {
                return Err("the GPU doesn't take the decoder's frames".into());
            }
            gl.bind_texture(TEXTURE_EXTERNAL_OES, Some(self.texture));
            (f.image_to_texture)(TEXTURE_EXTERNAL_OES, image);
            Ok(Bound {
                image,
                display,
                destroy: f.destroy_image,
                _frame: frame,
            })
        }
    }
}

#[derive(Default)]
struct State {
    /// To be drawn next.
    next: Option<Frame>,
    /// The frame in the texture, and the one before, which the GPU may still be drawing.
    shown: Option<Bound>,
    before: Option<Bound>,
    crop: [f32; 4],
    program: Option<Program>,
    failed: bool,
}

// Safety: EGL images may be destroyed on any thread; the rest is used on that of the GUI.
unsafe impl Send for State {}

impl State {
    fn draw(&mut self, gl: &glow::Context) -> Result<(), String> {
        if self.program.is_none() {
            self.program = Some(Program::new(gl)?);
        }
        let program = self.program.as_ref().unwrap();
        // Safety: on the thread of the OpenGL context; egui sets its state again afterwards.
        unsafe {
            gl.active_texture(glow::TEXTURE0);
            if let Some(frame) = self.next.take() {
                self.crop = frame.crop()?;
                let bound = program.bind(gl, frame)?;
                self.before = self.shown.replace(bound);
            }
            if self.shown.is_none() {
                return Ok(());
            }
            gl.use_program(Some(program.program));
            let [x, y, w, h] = self.crop;
            gl.uniform_4_f32(program.crop.as_ref(), x, y, w, h);
            gl.bind_texture(TEXTURE_EXTERNAL_OES, Some(program.texture));
            gl.bind_vertex_array(Some(program.vertices));
            gl.disable(glow::BLEND);
            gl.draw_arrays(glow::TRIANGLE_STRIP, 0, 4);
            gl.bind_texture(TEXTURE_EXTERNAL_OES, None);
        }
        Ok(())
    }
}

/// What the GUI draws the video with.
pub struct Picture {
    size: egui::Vec2,
    state: Arc<Mutex<State>>,
}

impl Picture {
    pub fn new(frame: Frame) -> Self {
        let mut picture = Self {
            size: egui::Vec2::ZERO,
            state: Arc::default(),
        };
        picture.set(frame);
        picture
    }

    pub fn set(&mut self, frame: Frame) {
        self.size = frame.size();
        self.state.lock().unwrap().next = Some(frame);
    }

    pub fn size(&self) -> egui::Vec2 {
        self.size
    }

    pub fn paint(&self, ui: &egui::Ui, rect: egui::Rect) {
        let state = self.state.clone();
        ui.painter().add(egui::PaintCallback {
            rect,
            callback: Arc::new(CallbackFn::new(move |_, painter: &egui_glow::Painter| {
                let mut state = state.lock().unwrap();
                if !state.failed
                    && let Err(e) = state.draw(painter.gl())
                {
                    state.failed = true;
                    // To the log of the system.
                    eprintln!("picture: {e}");
                }
            })),
        });
    }
}
