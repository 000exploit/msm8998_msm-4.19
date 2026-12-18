// SPDX-License-Identifier: GPL-2.0
/*
 * netlink interface
 *
 * Copyright (c) 2017 Goodix
 */
#include <linux/init.h>
#include <linux/module.h>
#include <linux/types.h>
#include <net/sock.h>
#include <net/netlink.h>

#include "gf_spi.h"

#define MAX_MSGSIZE 32

static int pid = -1;
static struct sock *gf_nl_sk;

void sendnlmsg(char *message)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	int len = NLMSG_SPACE(MAX_MSGSIZE);
	size_t slen;
	int ret;

	if (!message || !gf_nl_sk || pid <= 0)
		return;

	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb) {
		pr_err("alloc_skb error\n");
		return;
	}

	slen = strnlen(message, MAX_MSGSIZE - 1);
	nlh = nlmsg_put(skb, 0, 0, 0, MAX_MSGSIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}

	NETLINK_CB(skb).portid = 0;
	NETLINK_CB(skb).dst_group = 0;
	memcpy(NLMSG_DATA(nlh), message, slen + 1);

	ret = netlink_unicast(gf_nl_sk, skb, pid, MSG_DONTWAIT);
	if (ret < 0)
		pr_err("send msg failed ret %d\n", ret);
}

static void nl_data_ready(struct sk_buff *skb)
{
	struct nlmsghdr *nlh;
	u32 portid;

	if (skb->len < NLMSG_HDRLEN)
		return;

	nlh = nlmsg_hdr(skb);
	if (nlh->nlmsg_len < NLMSG_HDRLEN || nlh->nlmsg_len > skb->len)
		return;

	/* nlmsg_pid is sender-controlled; use the kernel-recorded portid. */
	portid = NETLINK_CB(skb).portid;
	if (!portid)
		return;

	pid = portid;
}

int netlink_init(void)
{
	struct netlink_kernel_cfg netlink_cfg;

	memset(&netlink_cfg, 0, sizeof(struct netlink_kernel_cfg));

	netlink_cfg.groups = 0;
	netlink_cfg.flags = 0;
	netlink_cfg.input = nl_data_ready;

	gf_nl_sk = netlink_kernel_create(&init_net, NETLINK_TEST,
					 &netlink_cfg);
	if (!gf_nl_sk) {
		pr_err("create netlink socket error\n");
		return 1;
	}

	return 0;
}

void netlink_exit(void)
{
	if (gf_nl_sk) {
		netlink_kernel_release(gf_nl_sk);
		gf_nl_sk = NULL;
	}
	pid = -1;
}
