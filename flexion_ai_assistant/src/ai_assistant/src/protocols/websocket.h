#ifndef _WEBSOCKET_H_
#define _WEBSOCKET_H_

#include <string>
#include <functional>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <map>
#include <memory>

class WebSocket {
public:
    using DataCallback = std::function<void(const char* data, size_t len, bool binary)>;
    using DisconnectedCallback = std::function<void()>;

    WebSocket();
    ~WebSocket();

    // Disable copy
    WebSocket(const WebSocket&) = delete;
    WebSocket& operator=(const WebSocket&) = delete;

    // Set HTTP headers for the connection
    void SetHeader(const std::string& key, const std::string& value);
    
    // Set callback for incoming data
    void OnData(DataCallback callback);
    
    // Set callback for disconnection
    void OnDisconnected(DisconnectedCallback callback);
    
    // Connect to WebSocket server
    bool Connect(const char* url);
    
    // Send text data
    bool Send(const std::string& data);
    
    // Send binary data
    bool Send(const void* data, size_t len, bool binary = false);
    
    // Check if connected
    bool IsConnected() const;
    
    // Get last error code
    int GetLastError() const;
    
    // Disconnect
    void Disconnect();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif // _WEBSOCKET_H_