//! A responder for USB Media Transfer Protocol (MTP) on top of `embassy_usb::class::mtp`: it
//! answers the operations of the PC ([`Responder`]) from a minimal file store in RAM ([`Store`]).
//! Replace the latter to serve, e.g., an SD card.

use defmt::*;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use embassy_usb::class::mtp::{
    ASSOC_ROOT_ONLY, CommandBlock, ContainerType, DeviceInfo, FORMAT_ALL, MAX_COMMAND_LEN, MtpClass, MtpError,
    MtpReader, MtpWriter, ObjectInfo, PARENT_ALL, PARENT_ROOT, ResponseBlock, STORAGE_ALL, StorageInfo, format,
    obj_prop, op, resp,
};
use embassy_usb::driver::Driver;
use embedded_io_async::{ErrorKind, ErrorType, Write};
use heapless::{String, Vec};
use static_cell::ConstStaticCell;

/// The one storage: physical storage 1, logical storage 1.
const STORAGE_ID: u32 = 0x0001_0001;
/// All objects, as the parameter of `DeleteObject`.
const ALL_OBJECTS: u32 = 0xFFFF_FFFF;

const MAX_OBJECTS: usize = 64;
/// The longest file name, in bytes of UTF-8.
const MAX_NAME: usize = 128;

/// The largest dataset, but for the files: an `ObjectInfo` with four strings of the full length.
const DATASET_LEN: usize = 52 + 4 * (1 + 255 * 2);

const OPERATIONS: &[u16] = &[
    op::GET_DEVICE_INFO,
    op::OPEN_SESSION,
    op::CLOSE_SESSION,
    op::GET_STORAGE_IDS,
    op::GET_STORAGE_INFO,
    op::GET_NUM_OBJECTS,
    op::GET_OBJECT_HANDLES,
    op::GET_OBJECT_INFO,
    op::GET_OBJECT,
    op::GET_PARTIAL_OBJECT,
    op::DELETE_OBJECT,
    op::SEND_OBJECT_INFO,
    op::SEND_OBJECT,
    op::FORMAT_STORE,
    op::GET_OBJECT_PROPS_SUPPORTED,
    op::GET_OBJECT_PROP_DESC,
    op::GET_OBJECT_PROP_VALUE,
    op::SET_OBJECT_PROP_VALUE,
];

const PROPERTIES: &[u16] = &[
    obj_prop::STORAGE_ID,
    obj_prop::OBJECT_FORMAT,
    obj_prop::PROTECTION_STATUS,
    obj_prop::OBJECT_SIZE,
    obj_prop::OBJECT_FILE_NAME,
    obj_prop::DATE_MODIFIED,
    obj_prop::PARENT_OBJECT,
    obj_prop::PERSISTENT_UID,
    obj_prop::NAME,
];

/// A file or a folder.
struct Object {
    handle: u32,
    /// The handle of the folder it is in, or [`PARENT_ROOT`].
    parent: u32,
    format: u16,
    name: String<MAX_NAME>,
    /// `YYYYMMDDThhmmss`, as the PC sent it.
    modified: String<24>,
    offset: usize,
    len: usize,
}

impl Object {
    fn is_folder(&self) -> bool {
        self.format == format::ASSOCIATION
    }

    fn info(&self) -> ObjectInfo<'_> {
        let info = if self.is_folder() {
            ObjectInfo::folder(STORAGE_ID, self.parent, &self.name)
        } else {
            ObjectInfo::file(STORAGE_ID, self.parent, self.format, self.len as u32, &self.name)
        };
        ObjectInfo {
            modification_date: &self.modified,
            ..info
        }
    }
}

/// A minimal file store in RAM. The contents of the files are next to each other, in the order
/// of `objects`: deleting one moves those behind it.
pub struct Store {
    data: &'static mut [u8],
    objects: Vec<Object, MAX_OBJECTS>,
    next_handle: u32,
    /// The file that `Recording` writes, the last one. The PC doesn't see it until it is done.
    recording: Option<u32>,
}

impl Store {
    pub fn new(data: &'static mut [u8]) -> Self {
        Self {
            data,
            objects: Vec::new(),
            next_handle: 1,
            recording: None,
        }
    }

    fn used(&self) -> usize {
        self.objects.last().map_or(0, |o| o.offset + o.len)
    }

    fn free(&self) -> usize {
        self.data.len() - self.used()
    }

    fn get(&self, handle: u32) -> Option<&Object> {
        self.objects.iter().find(|o| o.handle == handle)
    }

    fn content(&self, object: &Object) -> &[u8] {
        &self.data[object.offset..object.offset + object.len]
    }

    /// Add a file to the root folder. Fails if there is no room for it.
    pub fn add_file(&mut self, name: &str, format: u16, content: &[u8]) -> Result<(), ()> {
        self.add(PARENT_ROOT, format, name, "", content.len()).map_err(|_| ())?;
        let end = self.used();
        self.data[end - content.len()..end].copy_from_slice(content);
        Ok(())
    }

    /// Add an object with room for `len` bytes. Fails with the response code to give the PC.
    fn add(&mut self, parent: u32, format: u16, name: &str, modified: &str, len: usize) -> Result<u32, u16> {
        if parent != PARENT_ROOT && !self.get(parent).is_some_and(Object::is_folder) {
            return Err(resp::INVALID_PARENT_OBJECT);
        }
        if self.recording.is_some() {
            // It takes the room at the end.
            return Err(resp::DEVICE_BUSY);
        }
        if len > self.free() {
            return Err(resp::STORE_FULL);
        }
        let handle = self.next_handle;
        let object = Object {
            handle,
            parent,
            format,
            name: valid_name(name)?,
            modified: String::try_from(modified).unwrap_or_default(),
            offset: self.used(),
            len,
        };
        self.objects.push(object).map_err(|_| resp::STORE_FULL)?;
        self.next_handle += 1;
        Ok(handle)
    }

    /// Delete an object, with everything in it if it is a folder.
    fn delete(&mut self, handle: u32) {
        while let Some(child) = self.objects.iter().find(|o| o.parent == handle).map(|o| o.handle) {
            self.delete(child);
        }
        if let Some(i) = self.objects.iter().position(|o| o.handle == handle) {
            let used = self.used();
            let Object { offset, len, .. } = self.objects.remove(i);
            self.data.copy_within(offset + len..used, offset);
            for o in &mut self.objects[i..] {
                o.offset -= len;
            }
        }
    }

    /// The handles for `GetObjectHandles` and `GetNumObjects`.
    fn list(&self, format: u16, parent: u32) -> Vec<u32, MAX_OBJECTS> {
        self.objects
            .iter()
            .filter(|o| Some(o.handle) != self.recording)
            .filter(|o| format == FORMAT_ALL || o.format == format)
            .filter(|o| match parent {
                PARENT_ALL => true,
                ASSOC_ROOT_ONLY => o.parent == PARENT_ROOT,
                _ => o.parent == parent,
            })
            .map(|o| o.handle)
            .collect()
    }
}

/// The store, for the [`Responder`] and the firmware. The responder holds it during an operation,
/// the transfer of a file included.
pub type SharedStore = Mutex<CriticalSectionRawMutex, Store>;

/// A file that the firmware writes, of a length not known before.
///
/// The PC sees it once [`finish`](Self::finish) is called, and can't send files until then.
pub struct Recording {
    store: &'static SharedStore,
    handle: u32,
}

impl Recording {
    /// Start a file in the root folder. Fails if there is one being written, or too many files.
    pub async fn start(store: &'static SharedStore, name: &str, format: u16) -> Result<Self, ()> {
        let mut s = store.lock().await;
        let handle = s.add(PARENT_ROOT, format, name, "", 0).map_err(|_| ())?;
        s.recording = Some(handle);
        Ok(Self { store, handle })
    }

    /// The bytes written.
    pub async fn len(&self) -> usize {
        self.store.lock().await.get(self.handle).map_or(0, |o| o.len)
    }

    /// End the file after its first `len` bytes, or delete it if that is none.
    pub async fn finish(self, len: usize) {
        let mut s = self.store.lock().await;
        s.recording = None;
        if len == 0 {
            s.delete(self.handle);
        } else if let Some(object) = s.objects.iter_mut().find(|o| o.handle == self.handle) {
            object.len = object.len.min(len);
        }
    }
}

impl ErrorType for Recording {
    type Error = ErrorKind;
}

impl Write for Recording {
    /// Fails if the storage is full, or if the PC formatted it.
    async fn write(&mut self, buf: &[u8]) -> Result<usize, ErrorKind> {
        let mut s = self.store.lock().await;
        let start = s.used();
        let free = s.free();
        match s.objects.last_mut() {
            Some(object) if object.handle == self.handle && buf.len() <= free => object.len += buf.len(),
            _ => return Err(ErrorKind::OutOfMemory),
        }
        s.data[start..start + buf.len()].copy_from_slice(buf);
        Ok(buf.len())
    }

    async fn flush(&mut self) -> Result<(), ErrorKind> {
        Ok(())
    }
}

fn valid_name(name: &str) -> Result<String<MAX_NAME>, u16> {
    if name.is_empty() || name.contains(['/', '\\']) {
        return Err(resp::INVALID_PARAMETER);
    }
    String::try_from(name).map_err(|_| resp::INVALID_PARAMETER)
}

/// An `ObjectPropDesc` dataset: the type of a property, and whether the PC may set it.
fn write_prop_desc(w: &mut MtpWriter<'_>, prop: u16) -> Result<(), MtpError> {
    const UINT16: u16 = 0x0004;
    const UINT32: u16 = 0x0006;
    const UINT64: u16 = 0x0008;
    const UINT128: u16 = 0x000A;
    const STR: u16 = 0xFFFF;

    // The data type, and the length of its default value, all zero: an empty string is one zero.
    let (data_type, len) = match prop {
        obj_prop::OBJECT_FORMAT | obj_prop::PROTECTION_STATUS => (UINT16, 2),
        obj_prop::STORAGE_ID | obj_prop::PARENT_OBJECT => (UINT32, 4),
        obj_prop::OBJECT_SIZE => (UINT64, 8),
        obj_prop::PERSISTENT_UID => (UINT128, 16),
        _ => (STR, 1),
    };
    let writable = matches!(prop, obj_prop::OBJECT_FILE_NAME | obj_prop::NAME);
    w.write_u16(prop)?;
    w.write_u16(data_type)?;
    w.write_u8(writable as u8)?;
    w.write_bytes(&[0; 16][..len])?;
    w.write_u32(0)?; // group code
    w.write_u8(0) // no form: any value
}

fn write_prop_value(w: &mut MtpWriter<'_>, prop: u16, object: &Object) -> Result<(), MtpError> {
    match prop {
        obj_prop::STORAGE_ID => w.write_u32(STORAGE_ID),
        obj_prop::OBJECT_FORMAT => w.write_u16(object.format),
        obj_prop::PROTECTION_STATUS => w.write_u16(0),
        obj_prop::OBJECT_SIZE => w.write_u64(object.len as u64),
        obj_prop::DATE_MODIFIED => w.write_string(&object.modified),
        obj_prop::PARENT_OBJECT => w.write_u32(object.parent),
        obj_prop::PERSISTENT_UID => w.write_bytes(&u128::from(object.handle).to_le_bytes()),
        _ => w.write_string(&object.name),
    }
}

/// What to answer the PC with: the response code, and its parameters.
type Response = (u16, Vec<u32, 5>);

fn code(code: u16) -> Response {
    (code, Vec::new())
}

/// Answers the operations of the PC.
pub struct Responder<D: Driver<'static>> {
    mtp: MtpClass<'static, D>,
    store: &'static SharedStore,
    /// What the PC calls the device.
    model: &'static str,
    session: bool,
    /// The object of the last `SendObjectInfo`, whose contents `SendObject` brings.
    pending: Option<u32>,
    transfer: &'static mut [u8],
    dataset: &'static mut [u8; DATASET_LEN],
}

impl<D: Driver<'static>> Responder<D> {
    /// `transfer` is the buffer for the USB transfers to the PC.
    pub fn new(
        mtp: MtpClass<'static, D>,
        store: &'static SharedStore,
        model: &'static str,
        transfer: &'static mut [u8],
    ) -> Self {
        static DATASET: ConstStaticCell<[u8; DATASET_LEN]> = ConstStaticCell::new([0; DATASET_LEN]);
        Self {
            mtp,
            store,
            model,
            session: false,
            pending: None,
            transfer,
            dataset: DATASET.take(),
        }
    }

    pub async fn run(&mut self) -> ! {
        loop {
            self.mtp.wait_connection().await;
            info!("MTP: connected");
            self.session = false;
            while !matches!(self.transaction().await, Err(MtpError::Endpoint(_))) {}
            self.drop_pending().await;
            info!("MTP: disconnected");
        }
    }

    /// Get an operation, carry it out and respond.
    async fn transaction(&mut self) -> Result<(), MtpError> {
        let control = self.mtp.shared();
        // The request to cancel comes first: the PC's next operation may follow at once, and must
        // not end up in the file that is being received.
        let result = match select(control.wait_abort(), self.operation()).await {
            Either::First(abort) => Err(abort),
            Either::Second(result) => result,
        };
        if let Err(e) = result {
            info!("MTP: transaction ended: {}", e);
            self.drop_pending().await;
            if e == MtpError::Reset {
                self.session = false;
            }
            // The PC polls the status until the device is ready again.
            control.set_device_status(resp::OK);
        }
        result
    }

    async fn operation(&mut self) -> Result<(), MtpError> {
        let mut command = self.mtp.read_command(&mut self.transfer[..]).await?;
        let (code, params) = loop {
            debug!("MTP: operation {:04x} {:08x}", command.operation, command.params());
            if command.operation != op::SEND_OBJECT {
                self.drop_pending().await;
            }
            match self.execute(&command).await {
                Err(MtpError::UnexpectedContainerType {
                    actual: ContainerType::Command,
                    ..
                }) => {
                    // The PC gave up before it sent any data, and goes on with its next operation:
                    // libmtp does so without a cancel request.
                    info!("MTP: operation {:04x}: no data", command.operation);
                    self.drop_pending().await;
                    command = CommandBlock::decode(&self.transfer[..MAX_COMMAND_LEN])?;
                }
                Err(e) if !matches!(e, MtpError::Endpoint(_)) => {
                    warn!("MTP: {}", e);
                    self.drop_pending().await;
                    // A PC that cancels an upload ends the data early, then sends the cancel request,
                    // and expects no response. The request ends this wait, see `transaction`.
                    Timer::after_millis(100).await;
                    break code(resp::INCOMPLETE_TRANSFER);
                }
                result => break result?,
            }
        };
        if code != resp::OK {
            info!("MTP: operation {:04x}: response {:04x}", command.operation, code);
        }
        let response = ResponseBlock::with_params(code, command.transaction_id, &params)?;
        self.mtp.write_response(&response).await
    }

    /// Forget a file whose contents didn't come. An empty one has none to wait for.
    async fn drop_pending(&mut self) {
        if let Some(handle) = self.pending.take() {
            let mut store = self.store.lock().await;
            if store.get(handle).is_some_and(|o| o.len > 0) {
                store.delete(handle);
            }
        }
    }

    async fn execute(&mut self, command: &CommandBlock) -> Result<Response, MtpError> {
        let p = |i| command.param_or_zero(i);
        if !self.session && !matches!(command.operation, op::GET_DEVICE_INFO | op::OPEN_SESSION) {
            return Ok(code(resp::SESSION_NOT_OPEN));
        }

        let mut store = self.store.lock().await;
        let store = &mut *store;
        let mut w = MtpWriter::new(&mut self.dataset[..]);
        match command.operation {
            op::GET_DEVICE_INFO => DeviceInfo {
                operations_supported: OPERATIONS,
                playback_formats: &[format::UNDEFINED, format::ASSOCIATION, format::TEXT, format::MP4],
                model: self.model,
                serial_number: "12345678",
                ..Default::default()
            }
            .write_to(&mut w)?,
            op::OPEN_SESSION => {
                let already_open = core::mem::replace(&mut self.session, true);
                return Ok(code(if already_open {
                    resp::SESSION_ALREADY_OPEN
                } else {
                    resp::OK
                }));
            }
            op::CLOSE_SESSION => {
                self.session = false;
                return Ok(code(resp::OK));
            }
            op::GET_STORAGE_IDS => w.write_u32_array(&[STORAGE_ID])?,
            op::GET_STORAGE_INFO | op::FORMAT_STORE if p(0) != STORAGE_ID => {
                return Ok(code(resp::INVALID_STORAGE_ID));
            }
            op::GET_STORAGE_INFO => StorageInfo {
                max_capacity: store.data.len() as u64,
                free_space_in_bytes: store.free() as u64,
                storage_description: "RAM",
                ..Default::default()
            }
            .write_to(&mut w)?,
            op::FORMAT_STORE => {
                store.objects.clear();
                return Ok(code(resp::OK));
            }
            op::GET_NUM_OBJECTS | op::GET_OBJECT_HANDLES => {
                let (storage, parent) = (p(0), p(2));
                if storage != STORAGE_ALL && storage != STORAGE_ID {
                    return Ok(code(resp::INVALID_STORAGE_ID));
                }
                if !matches!(parent, PARENT_ALL | ASSOC_ROOT_ONLY) && store.get(parent).is_none() {
                    return Ok(code(resp::INVALID_OBJECT_HANDLE));
                }
                let handles = store.list(p(1) as u16, parent);
                if command.operation == op::GET_NUM_OBJECTS {
                    return Ok((resp::OK, Vec::from_iter([handles.len() as u32])));
                }
                w.write_u32_array(&handles)?;
            }
            op::GET_OBJECT_INFO => match store.get(p(0)) {
                Some(object) => object.info().write_to(&mut w)?,
                None => return Ok(code(resp::INVALID_OBJECT_HANDLE)),
            },
            op::GET_OBJECT_PROPS_SUPPORTED => w.write_u16_array(PROPERTIES)?,
            op::GET_OBJECT_PROP_DESC => {
                let prop = p(0) as u16;
                if !PROPERTIES.contains(&prop) {
                    return Ok(code(resp::OBJECT_PROP_NOT_SUPPORTED));
                }
                write_prop_desc(&mut w, prop)?;
            }
            op::GET_OBJECT_PROP_VALUE => {
                let prop = p(1) as u16;
                match store.get(p(0)) {
                    Some(_) if !PROPERTIES.contains(&prop) => return Ok(code(resp::OBJECT_PROP_NOT_SUPPORTED)),
                    Some(object) => write_prop_value(&mut w, prop, object)?,
                    None => return Ok(code(resp::INVALID_OBJECT_HANDLE)),
                }
            }
            op::SET_OBJECT_PROP_VALUE => return self.set_prop(store, p(0), p(1) as u16).await,
            op::DELETE_OBJECT => {
                match p(0) {
                    ALL_OBJECTS => store.objects.clear(),
                    handle if store.get(handle).is_some() => store.delete(handle),
                    _ => return Ok(code(resp::INVALID_OBJECT_HANDLE)),
                }
                return Ok(code(resp::OK));
            }
            op::GET_OBJECT => return self.get_object(store, command, 0, usize::MAX).await,
            op::GET_PARTIAL_OBJECT => return self.get_object(store, command, p(1) as usize, p(2) as usize).await,
            op::SEND_OBJECT_INFO => return self.send_object_info(store, p(0), p(1)).await,
            op::SEND_OBJECT => return self.send_object(store).await,
            _ => return Ok(code(resp::OPERATION_NOT_SUPPORTED)),
        }

        // The operations that didn't return have a dataset for the PC.
        self.mtp
            .write_data(
                command.operation,
                command.transaction_id,
                w.as_slice(),
                &mut self.transfer[..],
            )
            .await?;
        Ok(code(resp::OK))
    }

    /// Send a file, or a part of it.
    async fn get_object(
        &mut self,
        store: &Store,
        command: &CommandBlock,
        offset: usize,
        max: usize,
    ) -> Result<Response, MtpError> {
        let object = match store.get(command.param_or_zero(0)) {
            Some(object) if !object.is_folder() => object,
            _ => return Ok(code(resp::INVALID_OBJECT_HANDLE)),
        };
        let content = store.content(object);
        let Some(content) = content.get(offset..) else {
            return Ok(code(resp::INVALID_PARAMETER));
        };
        let content = &content[..content.len().min(max)];
        self.mtp
            .write_data(
                command.operation,
                command.transaction_id,
                content,
                &mut self.transfer[..],
            )
            .await?;
        let mut params = Vec::new();
        if command.operation == op::GET_PARTIAL_OBJECT {
            let _ = params.push(content.len() as u32);
        }
        Ok((resp::OK, params))
    }

    /// Create a file or a folder. The contents of a file come with `SendObject`.
    async fn send_object_info(&mut self, store: &mut Store, storage: u32, parent: u32) -> Result<Response, MtpError> {
        let (_, len) = self
            .mtp
            .read_data_all(&mut self.transfer[..], &mut self.dataset[..])
            .await?;
        if storage != 0 && storage != STORAGE_ID {
            return Ok(code(resp::INVALID_STORAGE_ID));
        }
        let dataset = &self.dataset[..len];
        let mut name = [0; MAX_NAME];
        let Ok(info) = ObjectInfo::decode(dataset, &mut name) else {
            return Ok(code(resp::INVALID_PARAMETER));
        };
        // `ObjectInfo::decode` skips the dates.
        let mut modified = [0; 24];
        let modified = read_modified(dataset, &mut modified).unwrap_or("");

        // 0 is for "anywhere", 0xFFFFFFFF for the root.
        let parent = if parent == ASSOC_ROOT_ONLY { PARENT_ROOT } else { parent };
        let folder = info.object_format == format::ASSOCIATION;
        let len = if folder {
            0
        } else {
            info.object_compressed_size as usize
        };
        match store.add(parent, info.object_format, info.filename, modified, len) {
            Ok(handle) => {
                info!(
                    "MTP: new: {} {}, {} bytes, modified {}",
                    handle, info.filename, len, modified
                );
                if !folder {
                    self.pending = Some(handle);
                }
                let parent = if parent == PARENT_ROOT { ASSOC_ROOT_ONLY } else { parent };
                Ok((resp::OK, Vec::from_iter([STORAGE_ID, parent, handle])))
            }
            Err(e) => Ok(code(e)),
        }
    }

    /// Receive the contents of the file that `SendObjectInfo` created.
    async fn send_object(&mut self, store: &mut Store) -> Result<Response, MtpError> {
        let mut reader = self.mtp.start_data_out(&mut self.transfer[..]).await?;
        let Some(object) = self.pending.and_then(|h| store.get(h)) else {
            reader.drain().await?;
            return Ok(code(resp::NO_VALID_OBJECT_INFO));
        };
        let (offset, len) = (object.offset, object.len);

        // `pending` stays set until all is there: whatever ends this early deletes the file.
        let mut received = 0;
        while received < len {
            match reader.read(&mut store.data[offset + received..offset + len]).await? {
                0 => break,
                n => received += n,
            }
        }
        let more = reader.read(&mut [0]).await? > 0;
        reader.drain().await?;
        if received < len || more {
            // `operation` deletes the file.
            return Err(MtpError::Truncated);
        }
        self.pending = None;
        Ok(code(resp::OK))
    }

    /// Set a property of an object: its name is the only one that can be set.
    async fn set_prop(&mut self, store: &mut Store, handle: u32, prop: u16) -> Result<Response, MtpError> {
        let (_, len) = self
            .mtp
            .read_data_all(&mut self.transfer[..], &mut self.dataset[..])
            .await?;
        let Some(object) = store.objects.iter_mut().find(|o| o.handle == handle) else {
            return Ok(code(resp::INVALID_OBJECT_HANDLE));
        };
        if !matches!(prop, obj_prop::OBJECT_FILE_NAME | obj_prop::NAME) {
            let known = PROPERTIES.contains(&prop);
            return Ok(code(if known {
                resp::ACCESS_DENIED
            } else {
                resp::OBJECT_PROP_NOT_SUPPORTED
            }));
        }
        let mut name = [0; MAX_NAME];
        let name = MtpReader::new(&self.dataset[..len])
            .read_string_utf8(&mut name)
            .map_err(|_| resp::INVALID_OBJECT_PROP_VALUE)
            .and_then(valid_name);
        Ok(code(match name {
            Ok(name) => {
                object.name = name;
                resp::OK
            }
            Err(e) => e,
        }))
    }
}

/// The modification date of an `ObjectInfo` dataset.
fn read_modified<'a>(dataset: &[u8], out: &'a mut [u8]) -> Result<&'a str, MtpError> {
    let mut r = MtpReader::new(dataset);
    r.read_bytes(52)?; // the fields before the strings
    r.skip_string()?; // the file name
    r.skip_string()?; // the capture date
    r.read_string_utf8(out)
}
