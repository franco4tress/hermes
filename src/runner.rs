//! Small, fixed-slot Cortex-M runner for the example application.
//!
//! Motor futures do not depend on this runner. It exists to poll a fixed set
//! of pinned tasks without a heap or an external executor.

use core::{
    future::Future,
    pin::Pin,
    sync::atomic::{AtomicBool, Ordering},
    task::{Context, Poll, RawWaker, RawWakerVTable, Waker},
};

#[cfg(target_arch = "arm")]
const MAX_TASKS: usize = 5;
#[cfg(target_arch = "arm")]
static READY: [AtomicBool; MAX_TASKS] = [const { AtomicBool::new(false) }; MAX_TASKS];

unsafe fn clone_waker(data: *const ()) -> RawWaker {
    RawWaker::new(data, &VTABLE)
}

unsafe fn wake(data: *const ()) {
    // Every waker points to an AtomicBool in a static readiness array.
    let ready = unsafe { &*data.cast::<AtomicBool>() };
    ready.store(true, Ordering::Release);
    signal();
}

unsafe fn drop_waker(_: *const ()) {}

static VTABLE: RawWakerVTable = RawWakerVTable::new(clone_waker, wake, wake, drop_waker);

#[cfg(target_arch = "arm")]
fn signal() {
    cortex_m::asm::sev();
}

#[cfg(not(target_arch = "arm"))]
fn signal() {}

fn poll_ready(
    tasks: &mut [Option<Pin<&mut dyn Future<Output = ()>>>],
    ready: &'static [AtomicBool],
) {
    for (index, task) in tasks.iter_mut().enumerate() {
        if !ready[index].swap(false, Ordering::AcqRel) {
            continue;
        }
        if let Some(future) = task {
            // The waker's data stays valid for every clone because `ready` is static.
            let raw = RawWaker::new((&ready[index] as *const AtomicBool).cast(), &VTABLE);
            let waker = unsafe { Waker::from_raw(raw) };
            if future.as_mut().poll(&mut Context::from_waker(&waker)) == Poll::Ready(()) {
                *task = None;
            }
        }
    }
}

fn has_ready(tasks: &[Option<Pin<&mut dyn Future<Output = ()>>>], ready: &[AtomicBool]) -> bool {
    tasks
        .iter()
        .enumerate()
        .any(|(index, task)| task.is_some() && ready[index].load(Ordering::Acquire))
}

#[cfg(target_arch = "arm")]
/// Run up to five pinned tasks, sleeping when none is ready.
///
/// Wakeups set a static readiness flag and issue `SEV`, so a wake between the
/// readiness check and `WFE` is retained. The runner does not dynamically
/// spawn tasks and never returns.
///
/// # Panics
///
/// Panics if more than five task slots are provided.
pub fn run(tasks: &mut [Option<Pin<&mut dyn Future<Output = ()>>>]) -> ! {
    assert!(tasks.len() <= MAX_TASKS);
    for ready in &READY[..tasks.len()] {
        ready.store(true, Ordering::Release);
    }
    loop {
        poll_ready(tasks, &READY);
        if !has_ready(tasks, &READY) {
            cortex_m::asm::wfe();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{has_ready, poll_ready};
    use core::{
        cell::RefCell,
        future::Future,
        pin::Pin,
        sync::atomic::{AtomicBool, AtomicUsize, Ordering},
        task::{Context, Poll, Waker},
    };

    static READY: [AtomicBool; 2] = [const { AtomicBool::new(false) }; 2];

    struct WakeOnce<'a>(&'a AtomicUsize);

    impl Future for WakeOnce<'_> {
        type Output = ();

        fn poll(self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
            if self.0.fetch_add(1, Ordering::SeqCst) == 0 {
                context.waker().wake_by_ref();
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        }
    }

    #[test]
    fn ready_tasks_are_polled_and_wake_during_poll_is_retained() {
        let first = AtomicUsize::new(0);
        let second = AtomicUsize::new(0);
        let mut first_task = core::pin::pin!(WakeOnce(&first));
        let mut second_task = core::pin::pin!(WakeOnce(&second));
        let mut tasks: [Option<Pin<&mut dyn Future<Output = ()>>>; 2] =
            [Some(first_task.as_mut()), Some(second_task.as_mut())];
        READY[0].store(true, Ordering::Release);
        READY[1].store(true, Ordering::Release);
        poll_ready(&mut tasks, &READY);
        assert_eq!(first.load(Ordering::SeqCst), 1);
        assert_eq!(second.load(Ordering::SeqCst), 1);
        assert!(has_ready(&tasks, &READY));
        poll_ready(&mut tasks, &READY);
        assert!(tasks.iter().all(Option::is_none));
        assert!(!has_ready(&tasks, &READY));
        poll_ready(&mut tasks, &READY);
        assert_eq!(first.load(Ordering::SeqCst), 2);
        assert_eq!(second.load(Ordering::SeqCst), 2);
    }

    #[test]
    fn pending_tasks_wait_until_woken_after_the_ready_check() {
        static DELAYED_READY: [AtomicBool; 1] = [AtomicBool::new(false)];

        struct Pending<'a> {
            polls: &'a AtomicUsize,
            waker: &'a RefCell<Option<Waker>>,
        }

        impl Future for Pending<'_> {
            type Output = ();

            fn poll(self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
                self.polls.fetch_add(1, Ordering::SeqCst);
                self.waker.replace(Some(context.waker().clone()));
                Poll::Pending
            }
        }

        let polls = AtomicUsize::new(0);
        let waker = RefCell::new(None);
        let mut future = core::pin::pin!(Pending {
            polls: &polls,
            waker: &waker
        });
        let mut tasks: [Option<Pin<&mut dyn Future<Output = ()>>>; 1] = [Some(future.as_mut())];
        DELAYED_READY[0].store(true, Ordering::Release);
        poll_ready(&mut tasks, &DELAYED_READY);
        assert!(!has_ready(&tasks, &DELAYED_READY));
        poll_ready(&mut tasks, &DELAYED_READY);
        assert_eq!(polls.load(Ordering::SeqCst), 1);
        waker.borrow().as_ref().unwrap().wake_by_ref();
        assert!(has_ready(&tasks, &DELAYED_READY));
        poll_ready(&mut tasks, &DELAYED_READY);
        assert_eq!(polls.load(Ordering::SeqCst), 2);
    }
}
