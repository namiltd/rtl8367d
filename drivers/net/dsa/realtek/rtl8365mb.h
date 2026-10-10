/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _REALTEK_RTL8365MB_H
#define _REALTEK_RTL8365MB_H

#include "realtek.h"

enum rtl8365mb_family {
	RTL8365MB_FAMILY_C,
	RTL8365MB_FAMILY_D,
};

struct rtl8365mb_jam_tbl_entry;

/**
 * struct rtl8365mb_family_info - family-specific data and operations
 * @family: silicon family identifier
 * @jam_table: family-specific initialization jam table, or NULL if the
 *	family needs none
 * @jam_size: number of entries in @jam_table, 0 if @jam_table is NULL
 * @ext_config_forcemode: program an external interface force-mode register
 */
struct rtl8365mb_family_info {
	enum rtl8365mb_family family;
	const struct rtl8365mb_jam_tbl_entry *jam_table;
	size_t jam_size;
	int (*ext_config_forcemode)(struct realtek_priv *priv, int port,
				    bool link, int speed, int duplex,
				    bool tx_pause, bool rx_pause);
};

const struct rtl8365mb_family_info *
rtl8365mb_get_family_info(const struct realtek_priv *priv);

#endif /* _REALTEK_RTL8365MB_H */
