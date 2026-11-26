git clone -b api-changes https://github.com/eclipse-zenoh/zenoh
cd zenoh
cargo build --bin zenohd --no-default-features --features transport_tcp --features transport_serial
RUST_LOG=debug ./target/debug/zenohd --no-multicast-scouting -l "serial//dev/ttyUSB1#baudrate=115200" -l "tcp/127.0.0.1:7447"
RUST_LOG=debug ./target/debug/zenohd --no-multicast-scouting -l "serial//dev/ttyUSB1#baudrate=115200" 