
#include "router_client.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <tuple>
#include <utility>

namespace radar {
namespace {
using Clock = std::chrono::steady_clock;

// Router 응답의 최대 크기(바이트). 비정상적으로 큰 데이터 수신을 방지한다.
constexpr std::size_t response_limit = 1024;

// 소켓 오류를 예외로 변환하여 호출한 쪽에서 처리하도록 한다.
[[noreturn]] void socket_error(const char * operation, int code = errno) {
  throw std::system_error(code, std::generic_category(), operation);
}

/**
 * 소켓이 송수신 가능한 상태가 될 때까지 대기한다.
 * 호출 전체에 동일한 제한 시각(deadline)을 적용하여
 * 재시도나 부분 수신으로 타임아웃이 계속 연장되지 않도록 한다.
 */
void wait_for(int fd, short events, Clock::time_point deadline) {
  while (true) {
    const auto remaining = deadline - Clock::now();
    if (remaining <= Clock::duration::zero()) {
      socket_error("Arduino Router RPC", ETIMEDOUT);
    }
    pollfd item{fd, events, 0};
    const int result = poll(&item, 1, std::chrono::ceil<std::chrono::milliseconds>(remaining).count());
    if (result > 0) {
      // 연결 종료 신호와 데이터가 동시에 도착할 수 있으므로 실제 recv/send에서 처리한다.
      return;
    }
    if (result == 0) {
      socket_error("Arduino Router RPC", ETIMEDOUT);
    }
    if (errno != EINTR) {
      socket_error("poll");
    }
  }
}
}  // namespace

// Router 소켓 경로와 RPC 제한 시간을 설정하고 입력값을 검사한다.
RouterClient::RouterClient(std::string path, int timeout_ms)
    : path_(std::move(path)), timeout_ms_(timeout_ms) {
  if (path_.empty() || path_.size() >= sizeof(sockaddr_un{}.sun_path) || timeout_ms_ <= 0) {
    throw std::invalid_argument("invalid Router socket path or RPC timeout");
  }
}

// 객체가 소멸하면 사용 중인 소켓을 닫는다.
RouterClient::~RouterClient() { close_connection(); }

void RouterClient::close_connection() {
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

/**
 * Arduino Router에 RPC 요청을 보내고 응답을 반환한다.
 *
 * 1. Unix 소켓 연결
 * 2. 요청을 MessagePack 바이너리로 직렬화
 * 3. 요청 전송 및 응답 수신
 * 4. 응답 역직렬화·검증
 *
 * Unix 소켓은 바이트 스트림이므로 데이터가 나누어 도착해도
 * 하나의 완전한 MessagePack 메시지로 조립해야 한다.
 */
msgpack::object_handle RouterClient::call(const std::string & method,
                                          const std::vector<std::int32_t> & args) {
  // 연결·전송·수신 전체에 하나의 타임아웃을 적용한다.
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms_);
  try {
    // 연결이 없다면 Arduino Router의 Unix 소켓에 새로 연결한다.
    if (fd_ < 0) {
      fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
      if (fd_ < 0) {
        socket_error("socket");
      }
      sockaddr_un address{};
      address.sun_family = AF_UNIX;
      std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
      if (connect(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
        if (errno != EINPROGRESS) {
          socket_error("connect Arduino Router");
        }
        wait_for(fd_, POLLOUT, deadline);
        int code = 0;
        socklen_t len = sizeof(code);
        if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &code, &len) < 0) {
          socket_error("getsockopt");
        }
        if (code != 0) {
          socket_error("connect Arduino Router", code);
        }
      }
    }

    // 공식 MessagePack-RPC 요청 형식: [요청 유형(0), ID, 함수 이름, 인자]
    msgpack::sbuffer request;
    const auto id = ++message_id_;
    msgpack::pack(request, std::make_tuple(0, id, method, args));

    // send()는 일부 데이터만 전송할 수 있으므로 전부 보낼 때까지 반복한다.
    std::size_t sent = 0;
    while (sent < request.size()) {
      wait_for(fd_, POLLOUT, deadline);
      const auto n = send(fd_, request.data() + sent, request.size() - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<std::size_t>(n);
      } else if (n == 0 || (errno != EINTR && errno != EAGAIN)) {
        socket_error("send Arduino Router", n == 0 ? EPIPE : errno);
      }
    }

    // 응답 크기와 데이터 구조에 제한을 설정하여 비정상 입력을 차단한다.
    const msgpack::unpack_limit limits(64, 0, response_limit, 0, 0, 8);
    msgpack::unpacker unpacker(nullptr, nullptr, response_limit, limits);
    msgpack::object_handle response;
    std::size_t received = 0;

    // recv()에서 나누어 받은 데이터를 모아 MessagePack 객체를 복원한다.
    while (!unpacker.next(response)) {
      if (received == response_limit) {
        throw std::runtime_error("Arduino Router response exceeds size limit");
      }
      wait_for(fd_, POLLIN, deadline);
      unpacker.reserve_buffer(response_limit - received);
      const auto n = recv(fd_, unpacker.buffer(), response_limit - received, 0);
      if (n > 0) {
        received += static_cast<std::size_t>(n);
        unpacker.buffer_consumed(n);
      } else if (n == 0 || (errno != EINTR && errno != EAGAIN)) {
        socket_error("receive Arduino Router", n == 0 ? ECONNRESET : errno);
      }
    }

    // RPC 응답 형식 [1, ID, 오류, 결과]와 요청 ID 일치 여부를 검사한다.
    const auto & value = response.get();
    if (unpacker.nonparsed_size() != 0 || value.type != msgpack::type::ARRAY ||
        value.via.array.size != 4 || value.via.array.ptr[0].as<int>() != 1 ||
        value.via.array.ptr[1].as<std::uint32_t>() != id) {
      throw std::runtime_error("unexpected Arduino Router response");
    }
    if (!value.via.array.ptr[2].is_nil()) {
      throw std::runtime_error("Arduino Router RPC error: " + std::to_string(id) + " (" + method + ")");
    }

    // 응답 결과와 데이터 메모리(zone)를 함께 반환하여 수명을 유지한다.
    msgpack::object result = value.via.array.ptr[3];
    return msgpack::object_handle(result, std::move(response.zone()));
  } catch (...) {
    // 통신 실패 후 늦게 도착한 응답이 다음 요청과 섞이지 않도록 연결을 초기화한다.
    close_connection();
    throw;
  }
}

}  // namespace radar
