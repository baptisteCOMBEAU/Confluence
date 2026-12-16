#ifndef BAND_KERNEL_H_INCLUDED
#define BAND_KERNEL_H_INCLUDED

#include <concepts>
#include <memory>
#include <type_traits>

// Référence vers une fonction void(int rowBegin, int rowEnd), le plus souvent une lambda.
// Ni copie ni allocation, contrairement à std::function. En échange, la fonction doit rester
// en vie tant que le BandKernel est utilisé : le passer directement à BandDispatcher::Run.
class BandKernel
{
public:
    // Accepte toute fonction appelable avec (int, int), sauf un autre BandKernel (copie normale)
    template <typename Function>
        requires (!std::same_as<std::remove_cvref_t<Function>, BandKernel>) && std::invocable<Function&, int, int>
    BandKernel(Function&& _function) noexcept
        : m_function(const_cast<void*>(static_cast<void const*>(std::addressof(_function))))
        , m_call(&CallAs<std::remove_reference_t<Function>>)
    {
    }

    void operator()(int _rowBegin, int _rowEnd) const { m_call(m_function, _rowBegin, _rowEnd); }

private:
    using Call = void (*)(void* _function, int _rowBegin, int _rowEnd);

    // Redonne à _function son vrai type, puis l'appelle
    template <typename Function>
    static void CallAs(void* _function, int _rowBegin, int _rowEnd)
    {
        (*static_cast<Function*>(_function))(_rowBegin, _rowEnd);
    }

    void* m_function; // adresse de la fonction, type oublié
    Call  m_call;     // CallAs<vrai type>
};

#endif // !BAND_KERNEL_H_INCLUDED
