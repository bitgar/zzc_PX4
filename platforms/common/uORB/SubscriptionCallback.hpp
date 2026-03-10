/**
 * @file SubscriptionCallback.hpp
 *
 */

#pragma once

#include <uORB/SubscriptionInterval.hpp>
#include <containers/List.hpp>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

namespace uORB
{

// Subscription wrapper class with callbacks on new publications
class SubscriptionCallback : public SubscriptionInterval, public ListNode<SubscriptionCallback *>
{
public:
	/**
	 * Constructor
	 *
	 * @param meta The uORB metadata (usually from the ORB_ID() macro) for the topic.
	 * @param interval_us The requested maximum update interval in microseconds.
	 * @param instance The instance for multi sub.
	 */
	SubscriptionCallback(const orb_metadata *meta, uint32_t interval_us = 0, uint8_t instance = 0) :
		SubscriptionInterval(meta, interval_us, instance)
	{
	}

	virtual ~SubscriptionCallback()
	{
		unregisterCallback();
	};

	bool registerCallback()
	{
		if (!_registered) {
			// this是个指针。this里存放的是某个类的实例的首地址。
			// 比如说：类的名称是A。A a，这表示有一个类型为A的实例a。&a的值是0x0001 0001，也就是说
			// 实例a的首地址是0x0001 0001。那么cout<<this<<endl的结果是0x0001 0001，也就是说this里存放的
			// 的值是0x0001 0001。这就是说this是一个指针，这个指针指向实例a的首地址。
			if (_subscription.get_node() && Manager::register_callback(_subscription.get_node(), this)) {
				// registered
				_registered = true;

			} else {
				// force topic creation by subscribing with old API
				int fd = orb_subscribe_multi(_subscription.get_topic(), _subscription.get_instance());

				// try to register callback again
				if (_subscription.subscribe()) {
					if (_subscription.get_node() && Manager::register_callback(_subscription.get_node(), this)) {
						_registered = true;
					}
				}

				orb_unsubscribe(fd);
			}
		}

		return _registered;
	}

	void unregisterCallback()
	{
		if (_subscription.get_node()) {
			Manager::unregister_callback(_subscription.get_node(), this);
		}

		_registered = false;
	}

	/**
	 * Change subscription instance
	 * @param instance The new multi-Subscription instance
	 */
	bool ChangeInstance(uint8_t instance)
	{
		bool ret = false;

		if (instance != get_instance()) {
			const bool registered = _registered;

			if (registered) {
				unregisterCallback();
			}

			if (_subscription.ChangeInstance(instance)) {
				ret = true;
			}

			if (registered) {
				registerCallback();
			}

		} else {
			// already on desired index
			return true;
		}

		return ret;
	}

	virtual void call() = 0;

	bool registered() const { return _registered; }

protected:

	bool _registered{false};

};

// Subscription with callback that schedules a WorkItem
class SubscriptionCallbackWorkItem : public SubscriptionCallback
{
public:
	/**
	 * Constructor
	 *
	 * @param work_item The WorkItem that will be scheduled immediately on new publications.
	 * @param meta The uORB metadata (usually from the ORB_ID() macro) for the topic.
	 * @param instance The instance for multi sub.
	 */
	SubscriptionCallbackWorkItem(px4::WorkItem *work_item, const orb_metadata *meta, uint8_t instance = 0) :
		SubscriptionCallback(meta, 0, instance),	// interval 0
		_work_item(work_item)
	{
	}

	virtual ~SubscriptionCallbackWorkItem() = default;

	void call() override
	{
		// schedule immediately if updated (queue depth or subscription interval)
		if ((_required_updates == 0)
		    || (Manager::updates_available(_subscription.get_node(), _subscription.get_last_generation()) >= _required_updates)) {
			if (updated()) {
				_work_item->ScheduleNow();
			}
		}
	}

	/**
	 * Optionally limit callback until more samples are available.
	 *
	 * @param required_updates Number of queued updates required before a callback can be called.
	 */
	void set_required_updates(uint8_t required_updates)
	{
		// TODO: constrain to queue depth?
		_required_updates = required_updates;
	}

private:
	px4::WorkItem *_work_item;

	uint8_t _required_updates{0};
};

} // namespace uORB
