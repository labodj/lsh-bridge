#pragma once
#include <Arduino.h>
struct HomieRange
{};
inline std::string rejectHomie;
inline int attempted = 0;
inline std::string lastProperty;
inline unsigned lastQos = 0;
inline bool lastRetained = false;
struct HomieNode
{
    std::string id;
    bool retained = false;
    HomieNode(const char *id, const char *, const char *) : id(id)
    {}
    const char *getId() const
    {
        return id.c_str();
    }
    HomieNode &advertise(const char *)
    {
        return *this;
    }
    HomieNode &setName(const char *)
    {
        return *this;
    }
    HomieNode &setDatatype(const char *)
    {
        return *this;
    }
    HomieNode &setRetained(bool value)
    {
        retained = value;
        return *this;
    }
    template <class T> void settable(T)
    {}
    const HomieNode &setProperty(const char *property) const
    {
        lastProperty = id + "/" + property;
        lastQos = 0;
        lastRetained = retained;
        return *this;
    }
    const HomieNode &setQos(unsigned qos) const
    {
        lastQos = qos;
        return *this;
    }
    unsigned send(const char *) const
    {
        ++attempted;
        return id != rejectHomie;
    }
};
