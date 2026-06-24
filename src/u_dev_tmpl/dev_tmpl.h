#pragma once

#include <stdint.h>
#include <utility>
#include <type_traits>
#include <bits/unique_ptr.h>
#include <bits/shared_ptr.h>

#include "u_sys/btflg.h"
#include "u_sys/mutex.h"
#include "u_sys/utils.h"
#include "u_sys/sfq.h"
#include "u_sys/utils.h"

namespace dev_module
{
    enum class dev_state_flag_e 
    {
        initialized,
        have_error,
        have_clb,
    };

    enum class dev_sig_e : uint16_t
    {
        // 0...32 reserved by default sigs
        uSIGSTOP    = (uint16_t)ufo::sig_t::uSIGSTOP,
        uSIGINT     = (uint16_t)ufo::sig_t::uSIGINT,
        uSIGUSER    = (uint16_t)ufo::sig_t::uSIGUSR,

        /// 64...128
        dsACK_REQUEST = 64,
        dsACK_RESPONCE,
        dsRECONFIG,
        dsPAUSE,
        dsRESUME,
    };

    template<typename Ty, size_t ring_sz>
    class flat_ring_t
    {
    public:
        static constexpr Ty non_init_v = -1;
        using buf_t = std::array<Ty, ring_sz>;
    private:
        buf_t _ring;
        size_t _head = 0;
        size_t _tail = 0;
        size_t _count = 0;

    public:

        constexpr flat_ring_t() {
            _ring.fill(non_init_v);
        }
        
        bool push(const Ty& v)
        {
            bool rw = is_full();
            
            if (rw)
            {
                // При перезаписи сдвигаем head
                _head = (_head + 1) % ring_sz;
                rw = true;
            }
            else
            {
                _count++; // увеличиваем счетчик только если не полный
            }

            _ring[_tail] = v;
            _tail = (_tail + 1) % ring_sz;

            return rw;
        }

        Ty get_last()
        {
            size_t back_idx = (_tail == 0 ? ring_sz : _tail) - 1;
            return _ring[back_idx];
        }

        bool is_full() const
        {
            return _count == ring_sz;
        }

        std::size_t size() const
        {
            return _count;
        }

        constexpr std::size_t capacity() const
        {
            return ring_sz;
        }

        const buf_t &get() const { return _ring; }
    };
    
    template <typename data_t, typename cfg_t, size_t ering_sz = 10>
    class dev_tmpl_t
    {
    private:

        /// internal types:
        using eclb_t = void(*)(uint16_t ecode); 
        using lock_t = ufo::mutex_t;
        using sigv_t = uint16_t;

        struct internal_data_t
        {
            uint64_t _last_upd_ms = 0;              // timestamp
            uint32_t _upd_cnt = 0;
            data_t _data;
            data_t _prev;
            mutable bool _upd = false;
        };

        /// @brief type aligning via declaration order: (u32)
        struct internal_state_t
        {
            using state_e = dev_state_flag_e;
            using ering_t = flat_ring_t<uint8_t, ering_sz>;
            using flags_t = ufo::bit_flag_t<uint8_t>;

            flags_t                     _flags;             // flag field
            ering_t                     _ecodes;            // ring of ecodes
            uint16_t                    _eglobcnt = 0;      // global ecnt           
            eclb_t                      _eclb = nullptr;         
        };

    private:
        /// internal fields

        /// payload:
        internal_state_t                        _istate;
        cfg_t                                   _icfg;
        internal_data_t                         _idata;

        // thread sync
        ufo::sfq_t<uint16_t>                        _isig_q;
        std::shared_ptr<ufo::sfq_t<uint16_t>>       _esig_q;
        mutable lock_t                              _lock;
        
    public:

        dev_tmpl_t()
        {
            _isig_q = ufo::sfq_t<uint16_t>(5);
        }

        void set_callback(eclb_t clb)
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _istate._eclb = clb;
            _istate._flags.set(dev_state_flag_e::have_clb);
        }

        void remove_callback()
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _istate._eclb = nullptr;
            _istate._flags.unset(dev_state_flag_e::have_clb);
        }
        
        void set_external_sig_queue(const std::shared_ptr<ufo::sfq_t<uint16_t>>& shared)
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _esig_q = shared;
        }

        void reset_external_sig_queue()
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _esig_q.reset();
        }

        void reset_idata_stat()
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _idata._upd_cnt = 0;
            _idata._last_upd_ms = 0;
        }

        /// @brief 
        /// WARNING!!! 
        ///
        /// Pay attantion to lock and unlock funtions if use this funtion. For work with get_data_raw() and internal_view()
        ///
        /// WARNING!!!
        /// @return 
        lock_t& get_lock() 
        {
            return _lock;
        }

        /// @brief push error into error-ring_biffer. call callback if it was set 
        /// @param ecode code of error
        void set_error(uint8_t ecode)
        {
            ufo::lock_guard<lock_t> lock(_lock);
            ++_istate._ecnt;
            _istate._ecodes.push(ecode);
            _istate._flags.set(dev_state_flag_e::have_error);

            if (_istate._eclb)
            {
                _istate._eclb(ecode);
            }
        }

        /// @brief Set flag
        /// @param flag 
        /// @param togle 
        void set_flag(dev_state_flag_e flag, bool togle = false)
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);

            if (togle)
            {
                _istate._flags.togle(flag);
                return;
            }
            _istate._flags.set(flag);
        }

        /// @brief swap current data and prev and set new data
        /// @param data link to you data that should be copied-in
        void update_data(const data_t& data)
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);

            _idata._prev = _idata._data;
            _idata._data = data;
            _idata._last_upd_ms = ufo::utl::get_time_micros();
            ++_idata._upd_cnt;
            _idata._upd = true;
        }

        void set_cfg(const cfg_t& cfg)
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            _icfg = cfg;
        }
        

        /// @brief function for get copy of config
        /// @return 
        cfg_t get_cfg() const
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            return _icfg;
        }

        /// @brief 
        /// WARNING!!!
        /// 
        /// Pay attantion to lock (use get_lock() to get mutex) before call this funtion and unlock after that. 
        ///
        /// WARNING!!!
        /// @return link to internal data
        cfg_t& get_cfg_raw() 
        {
            return _icfg;
        }

        /// @brief 
        /// @param data link to your data-storage to copy 
        /// @param only_new flag that indicates that only updated last data should be copied. 
        /// @return In case only_new==true return true if data was copied, otherwise false.
        /// If !only_new always return true
        bool get_data(data_t& data, bool only_new = false) const
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);

            if (only_new)
            {
                if (_idata._upd)
                {
                    _idata._upd = false;
                    data = _idata._data;
                    return true;
                }
                return false;
            }
            _idata._upd = false;
            data = _idata._data;
            return true;
        }

        /// @brief 
        /// @param last link to your data-storage to copy last data
        /// @param prev link to your data-storage to copy previous data
        /// @param only_new flag that indicates that only updated last data should be copied. Previous data will copied independ on this flag.
        /// @return In case only_new==true return true if last-data was copied, otherwise false.
        /// If !only_new always return true
        bool get_data_all(data_t& last, data_t& prev, bool only_new = false) const
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);

            /// always do copy of prev
            prev = _idata._prev;

            /// full copy of get_data(data_t& data, bool only_new = false) for avoid double lock
            if (only_new)
            {
                if (_idata._upd)
                {
                    _idata._upd = false;
                    last = _idata._data;
                    return true;
                }
                return false;
            }
            _idata._upd = false;
            last = _idata._data;
            return true;
        }

        /// @brief 
        /// WARNING UNSAFE!!!
        /// 
        /// Pay attantion to lock (use get_lock() to get mutex) before call this funtion and unlock after that. 
        /// Before this function return link to internal data its do copy of current data to prev.
        /// If flag auto_upd is set, this function will forcefully set the upd-flag.
        ///
        /// WARNING!!!
        /// @param rm_upd forcefully unset the upd-flag.
        /// @return link to internal data
        data_t& get_data_raw(bool rm_upd = true) 
        {
            _idata._prev = _idata._data;
            if (rm_upd)
            {
                _idata._upd = false;
            }
            
            return _idata._data;
        }

        /// @brief 
        /// Function for get copy of internak data (idata)
        /// @return 
        internal_data_t get_idata() const
        {
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            return _idata;
        }


        /// @brief function for view on internal container. no modifications, only view
        ///
        /// WARNING UNSAFE!!!
        /// 
        /// Pay attantion to lock (use get_lock() to get mutex) before call this funtion and unlock after that. 
        /// 
        /// WARNING!!!
        /// @return ref to idata 
        const internal_data_t& internal_view() const
        {
            return _idata;
        }

        /// @brief function for fast modification in internal container.
        ///
        /// WARNING UNSAFE!!!
        /// 
        /// Pay attantion to lock (use get_lock() to get mutex) before call this funtion and unlock after that. 
        /// 
        /// WARNING!!!
        /// @return ref to idata 
        internal_data_t& internal_modify() 
        {
            return _idata;
        }

        /// @brief Function to get state flags
        /// @return 
        internal_state_t::flags_t get_flags() const { 
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            return _istate._flags; 
        }

        /// @brief Function to get error ring buffer
        /// @return 
        internal_state_t::ering_t get_ering() const { 
            ufo::lock_guard<ufo::mutex_t> lock(_lock);
            return _istate._ecodes; 
        }

        /// ============== thread sync ==============
        /// internal queue (isig)

        /// @brief Function for send signal to internal-sig-queue (isig). For default sfq-signals only
        ///
        /// Internal signal-queue used for send signals from external task (usually its parent task) to dev-task 
        /// @param sig sfq singal
        /// @return true if successfuly send
        bool send_isig(ufo::sig_t sig) const
        {
            return _isig_q.snd(static_cast<sigv_t>(sig));
        }
        
        /// @brief  Function for send internal-sig (isig). For dev signals only
        ///
        /// Internal signal-queue used for send signals from external task (usually its parent task) to dev-task 
        /// @param sig dev-signal
        /// @return true if successfuly send
        bool send_isig(dev_sig_e sig) const
        {
            return _isig_q.snd(static_cast<sigv_t>(sig));
        }
        
        /// @brief Function for send signal to internal-sig-queue (isig). 
        /// For user defined sigs. It has a different name on purpose. Template for use enum-classes and integral types too.
        ///
        /// Internal signal-queue used for send signals from external task (usually its parent task) to dev-task 
        /// @tparam Ty Numeric or integral type that may be staticaly cast to sigv_t and sizeof(Ty) == sizeof(sigv_t)
        /// @param sig should be in [129 ... uint16_max]
        /// @return true if successfuly send
        template<typename Ty, std::enable_if_t< sizeof(Ty) == sizeof(sigv_t), bool> = true>
        bool send_isig_user(Ty user_sig) const
        {
            return _isig_q.snd(static_cast<sigv_t>(user_sig));
        }
        
        /// @brief Function for reciev any signals (ufo::sig_t, dev_sig_e, user-defined...) from internal-sig-queue (isig).
        ///
        /// Internal signal-queue used for send signals from external task (usually its parent task) to dev-task 
        /// @param sig ref to your signal storage
        /// @param tm_ms time in ms for wait signal in queue
        /// @return true if successfuly send
        bool reciev_isig(sigv_t& sig, uint32_t tm_ms) const
        {
            return _isig_q.rcv(sig, ufo::utl::ms_to_tick(tm_ms));
        }

        /// external signals (esig)

        /// @brief Function for send signal to enternal-sig-queue (isig). For default sfq-signals only
        ///
        /// External signal-queue used for send signals from dev-task to external task (usually its parent task) 
        /// @param sig sfq singal
        /// @return true if successfuly send
        bool send_esig(ufo::sig_t sig) const
        {
            if (!_esig_q)
            {
                return false;
            }
            
            return _esig_q->snd(static_cast<sigv_t>(sig));
        }

        /// @brief  Function for send enternal-sig (isig). For dev signals only
        /// 
        /// External signal-queue used for send signals from dev-task to external task (usually its parent task) 
        /// @param sig dev-signal
        /// @return true if successfuly send
        bool send_esig(dev_sig_e sig) const
        {
            if (!_esig_q)
            {
                return false;
            }
            
            return _esig_q->snd(static_cast<sigv_t>(sig));
        }

        /// @brief Function for send signal to enternal-sig-queue (isig). 
        /// For user defined sigs. It has a different name on purpose. Template for use enum-classes and integral types too.
        /// 
        /// External signal-queue used for send signals from dev-task to external task (usually its parent task) 
        /// @tparam Ty Numeric or integral type that may be staticaly cast to sigv_t and sizeof(Ty) == sizeof(sigv_t)
        /// @param sig should be in [129 ... uint16_max]
        /// @return true if successfuly send
        template<typename Ty, std::enable_if_t< sizeof(Ty) == sizeof(sigv_t), bool> = true>
        bool send_esig_user(Ty user_sig) const
        {
            if (!_esig_q)
            {
                return false;
            }
            return _esig_q->snd(static_cast<sigv_t>(user_sig));
        }

        /// @brief Function for reciev any signals (ufo::sig_t, dev_sig_e, user-defined...) from external-sig-queue (isig).
        /// 
        /// External signal-queue used for send signals from dev-task to external task (usually its parent task) 
        /// @param sig ref to your signal storage
        /// @param tm_ms time in ms for wait signal in queue
        /// @return true if successfuly send
        bool reciev_esig(sigv_t& sig, uint32_t tm_ms) const
        {
            if (!_esig_q)
            {
                return false;
            }
            return _esig_q->rcv(sig, ufo::utl::ms_to_tick(tm_ms));
        }

    };

} // namespace dev_module