#![no_std]
#![no_main]

#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) {
    omnis_device::run::<false>(spawner).await
}
