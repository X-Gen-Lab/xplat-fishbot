/**
 * \file            network.h
 * \brief           Connection generation and worker lifetime contract.
 * \author          FishBot maintainers
 */

#ifndef FISHBOT_NETWORK_H
#define FISHBOT_NETWORK_H

#include "app.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * \brief           Check the connection generation of one worker session.
 * \param[in]       generation: Value sampled before agent discovery.
 * \return          False on any intervening disconnection.
 */
bool fb_network_online(uint32_t generation);

/**
 * \brief           Install a nonzero ID only while its network is current.
 * \param[in]       generation: Epoch observed before agent discovery.
 * \param[in]       session: ID of this synchronized executor instance.
 * \return          False if disconnection won the race with admission.
 */
bool fb_network_admit(uint32_t generation, uint64_t session);

/**
 * \brief           Discard delayed status reports from retired sessions.
 * \param[in]       generation: Wi-Fi connection epoch.
 * \param[in]       link: Borrowed only during this value copy.
 */
void fb_network_status(uint32_t generation, const fb_link_t* link);

/**
 * \brief           Attempt one session and drain it before returning.
 * \param[in]       agent: IPv4 text retained by the network owner.
 * \param[in]       generation: Wi-Fi connection epoch.
 * \return          False inhibits retry when cleanup was incomplete.
 */
bool fb_session_run(const char* agent, uint32_t generation);
#endif
