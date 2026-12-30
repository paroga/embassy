/// Bookkeeping for a ring in which a reader holds what it returned until the caller clears it,
/// as [`host::UsbPipeReader`](crate::host::UsbPipeReader) and [`EndpointReader`](crate::EndpointReader)
/// do. For driver implementations.
///
/// The held pieces lie one after the other, each at a multiple of `align` bytes from the start
/// of the ring, wrapping around to its start. Positions are offsets in the ring.
#[derive(Debug)]
pub struct HeldRing {
    len: usize,
    align: usize,
    /// The held pieces: `count` of them from `head` on. The next one goes to `tail` or later.
    head: usize,
    tail: usize,
    count: usize,
    /// The held pieces go on from `head` to the end of the ring, then from its start to `tail`.
    wrapped: bool,
    /// Where the piece held last starts, and its length.
    last: usize,
    last_len: usize,
}

impl HeldRing {
    /// The bookkeeping of a ring of `len` bytes, holding nothing.
    pub const fn new(len: usize, align: usize) -> Self {
        Self {
            len,
            align,
            head: 0,
            tail: 0,
            count: 0,
            wrapped: false,
            last: 0,
            last_len: 0,
        }
    }

    /// Where a piece of up to `max_len` bytes goes, after the held ones: the start of the ring
    /// if nothing is held. `None` if the held pieces leave no room for it.
    pub fn room(&self, max_len: usize) -> Option<usize> {
        if self.count == 0 {
            (max_len <= self.len).then_some(0)
        } else if self.wrapped {
            (self.head - self.tail >= max_len).then_some(self.tail)
        } else if self.len - self.tail >= max_len {
            Some(self.tail)
        } else {
            (self.head >= max_len).then_some(0)
        }
    }

    /// Holds the `n` bytes that arrived at `at`, which [`room`](Self::room) returned.
    pub fn hold(&mut self, at: usize, n: usize) {
        if self.count == 0 {
            (self.head, self.wrapped) = (at, false);
        } else if at < self.head {
            self.wrapped = true;
        }
        self.count += 1;
        self.last = at;
        self.last_len = n;
        self.tail = (at + n.next_multiple_of(self.align)).min(self.len);
    }

    /// Frees the held pieces, except the one held last if `keep_last`.
    pub fn clear(&mut self, keep_last: bool) {
        if keep_last && self.count > 0 {
            // The last piece is the newest: it ends at `tail`, without wrapping.
            (self.head, self.count, self.wrapped) = (self.last, 1, false);
        } else {
            self.count = 0;
        }
    }

    /// Where the piece held last starts, and its length, while it's held.
    pub fn last(&self) -> Option<(usize, usize)> {
        (self.count > 0).then_some((self.last, self.last_len))
    }

    /// The number of held pieces.
    pub fn count(&self) -> usize {
        self.count
    }
}

#[cfg(test)]
mod tests {
    use super::HeldRing;

    #[test]
    fn pieces_go_one_after_the_other_and_wrap_once_the_start_is_free() {
        let mut ring = HeldRing::new(100, 4);
        assert_eq!(ring.room(40), Some(0));
        ring.hold(0, 30);
        assert_eq!(ring.room(40), Some(32));
        ring.hold(32, 40);
        // 28 bytes left at the end, and the start is held.
        assert_eq!(ring.room(40), None);
        assert_eq!(ring.last(), Some((32, 40)));
        ring.clear(true);
        assert_eq!(ring.last(), Some((32, 40)));
        // Only the piece at 32 is held: the next one wraps.
        assert_eq!(ring.room(32), Some(0));
        ring.hold(0, 10);
        assert_eq!(ring.room(20), Some(12));
        assert_eq!(ring.room(21), None);
        ring.clear(false);
        assert_eq!((ring.count(), ring.room(100), ring.last()), (0, Some(0), None));
    }

    #[test]
    fn a_piece_held_after_a_clear_starts_the_ring_where_it_is() {
        // A driver that armed a DMA at `room` before the caller cleared everything.
        let mut ring = HeldRing::new(64, 32);
        ring.hold(0, 20);
        let at = ring.room(32).unwrap();
        ring.clear(false);
        ring.hold(at, 32);
        assert_eq!(ring.room(32), Some(0));
        ring.hold(0, 1);
        assert_eq!(ring.room(1), None);
    }
}
