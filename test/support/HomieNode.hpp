#pragma once
#include <Arduino.h>
struct HomieRange
{};
inline std::string rejectHomie;
inline int attempted = 0;
struct HomieNode
{
    std::string id;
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
    HomieNode &setRetained(bool)
    {
        return *this;
    }
    template <class T> void settable(T)
    {}
    const HomieNode &setProperty(const char *) const
    {
        return *this;
    }
    const HomieNode &overwriteSetter(bool) const
    {
        return *this;
    }
    const HomieNode &setQos(unsigned) const
    {
        return *this;
    }
    unsigned send(const char *) const
    {
        ++attempted;
        return id != rejectHomie;
    }
};
