#include "websocket.h"
#include <websocketpp/config/asio_client.hpp>
#include <websocketpp/client.hpp>
#include <iostream>

// ws://
typedef websocketpp::client<websocketpp::config::asio_client> client_t;
typedef websocketpp::config::asio_client::message_type::ptr message_ptr;

// wss://
// typedef websocketpp::client<websocketpp::config::asio_tls_client> client_t;
// typedef websocketpp::config::asio_tls_client::message_type::ptr message_ptr;
// typedef websocketpp::lib::shared_ptr<websocketpp::lib::asio::ssl::context> context_ptr;

struct WebSocket::Impl {
    client_t ws_client;
    websocketpp::connection_hdl connection_hdl;
    std::map<std::string, std::string> headers;
    
    DataCallback data_callback;
    DisconnectedCallback disconnected_callback;
    
    std::atomic<bool> connected{false};
    std::atomic<int> last_error{0};
    
    std::mutex connect_mutex;
    std::condition_variable connect_cv;
    
    std::thread io_thread;
    std::atomic<bool> should_stop{false};

    Impl() {
        // Initialize websocket client
        ws_client.clear_access_channels(websocketpp::log::alevel::all);
        ws_client.clear_error_channels(websocketpp::log::elevel::all);
        
        ws_client.init_asio();
        ws_client.start_perpetual();
        
        // Set handlers
        ws_client.set_open_handler([this](websocketpp::connection_hdl hdl) {
            on_open(hdl);
        });
        
        ws_client.set_message_handler([this](websocketpp::connection_hdl hdl, message_ptr msg) {
            on_message(hdl, msg);
        });
        
        ws_client.set_close_handler([this](websocketpp::connection_hdl hdl) {
            on_close(hdl);
        });
        
        ws_client.set_fail_handler([this](websocketpp::connection_hdl hdl) {
            on_fail(hdl);
        });
        
        // ws_client.set_tls_init_handler([this](websocketpp::connection_hdl hdl) {
        //     return on_tls_init(hdl);
        // });
        
        // Start IO thread
        io_thread = std::thread([this]() {
            ws_client.run();
        });
    }
    
    ~Impl() {
        should_stop = true;
        ws_client.stop_perpetual();
        
        if (connected) {
            try {
                ws_client.close(connection_hdl, websocketpp::close::status::normal, "");
            } catch (...) {}
        }
        
        ws_client.stop();
        
        if (io_thread.joinable()) {
            io_thread.join();
        }
    }
    
    void on_open(websocketpp::connection_hdl hdl) {
        std::lock_guard<std::mutex> lock(connect_mutex);
        connected = true;
        connection_hdl = hdl;
        last_error = 0;
        connect_cv.notify_all();
    }
    
    void on_message(websocketpp::connection_hdl hdl, message_ptr msg) {
        if (data_callback) {
            const std::string& payload = msg->get_payload();
            bool is_binary = (msg->get_opcode() == websocketpp::frame::opcode::binary);
            data_callback(payload.c_str(), payload.size(), is_binary);
        }
    }
    
    void on_close(websocketpp::connection_hdl hdl) {
        connected = false;
        if (disconnected_callback) {
            disconnected_callback();
        }
    }
    
    void on_fail(websocketpp::connection_hdl hdl) {
        std::lock_guard<std::mutex> lock(connect_mutex);
        connected = false;
        last_error = -1;
        
        try {
            client_t::connection_ptr con = ws_client.get_con_from_hdl(hdl);
            std::error_code ec = con->get_ec();
            last_error = ec.value();
        } catch (...) {}
        
        connect_cv.notify_all();
    }
    
    // wss://才使用 , ws://不使用此方法
    // context_ptr on_tls_init(websocketpp::connection_hdl hdl) {
    //     context_ptr ctx = std::make_shared<websocketpp::lib::asio::ssl::context>(
    //         websocketpp::lib::asio::ssl::context::sslv23);
    //     try {
    //         ctx->set_options(websocketpp::lib::asio::ssl::context::default_workarounds |
    //                        websocketpp::lib::asio::ssl::context::no_sslv2 |
    //                        websocketpp::lib::asio::ssl::context::no_sslv3 |
    //                        websocketpp::lib::asio::ssl::context::single_dh_use);
    //         // For production, you should verify the certificate
    //         ctx->set_verify_mode(websocketpp::lib::asio::ssl::verify_none);
    //     } catch (std::exception& e) {
    //         std::cerr << "TLS init error: " << e.what() << std::endl;
    //     }
    //     return ctx;
    // }
};

WebSocket::WebSocket() : impl_(std::make_unique<Impl>()) {}

WebSocket::~WebSocket() {
    Disconnect();
}

void WebSocket::SetHeader(const std::string& key, const std::string& value) {
    impl_->headers[key] = value;
}

void WebSocket::OnData(DataCallback callback) {
    impl_->data_callback = std::move(callback);
}

void WebSocket::OnDisconnected(DisconnectedCallback callback) {
    impl_->disconnected_callback = std::move(callback);
}

bool WebSocket::Connect(const char* url) {
    if (impl_->connected) {
        return true;
    }
    
    websocketpp::lib::error_code ec;
    client_t::connection_ptr con = impl_->ws_client.get_connection(url, ec);
    
    if (ec) {
        std::cerr << "Connection creation error: " << ec.message() << std::endl;
        impl_->last_error = ec.value();
        return false;
    }
    
    // Add custom headers
    for (const auto& [key, value] : impl_->headers) {
        con->append_header(key, value);
    }
    
    impl_->ws_client.connect(con);
    
    // Wait for connection with timeout
    std::unique_lock<std::mutex> lock(impl_->connect_mutex);
    bool success = impl_->connect_cv.wait_for(lock, std::chrono::seconds(10),
        [this]() { return impl_->connected.load() || impl_->last_error != 0; });
    
    if (!success || !impl_->connected) {
        std::cerr << "Connection timeout or failed" << std::endl;
        impl_->last_error = impl_->last_error != 0 ? static_cast<int>(impl_->last_error.load()) : -2;
        return false;
    }
    
    return true;
}

bool WebSocket::Send(const std::string& data) {
    return Send(data.c_str(), data.length(), false);
}

bool WebSocket::Send(const void* data, size_t len, bool binary) {
    if (!impl_->connected) {
        return false;
    }
    
    try {
        websocketpp::lib::error_code ec;
        auto opcode = binary ? websocketpp::frame::opcode::binary 
                             : websocketpp::frame::opcode::text;
        
        impl_->ws_client.send(impl_->connection_hdl, data, len, opcode, ec);
        
        if (ec) {
            std::cerr << "Send error: " << ec.message() << std::endl;
            impl_->last_error = ec.value();
            return false;
        }
        
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Send exception: " << e.what() << std::endl;
        return false;
    }
}

bool WebSocket::IsConnected() const {
    return impl_->connected;
}

int WebSocket::GetLastError() const {
    return impl_->last_error;
}

void WebSocket::Disconnect() {
    if (!impl_->connected) {
        return;
    }
    
    try {
        websocketpp::lib::error_code ec;
        impl_->ws_client.close(impl_->connection_hdl, 
                              websocketpp::close::status::normal, "", ec);
        impl_->connected = false;
    } catch (const std::exception& e) {
        std::cerr << "Disconnect exception: " << e.what() << std::endl;
    }
}