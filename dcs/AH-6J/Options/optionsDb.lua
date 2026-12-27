local DbOption  = require('Options.DbOption')
local i18n	    = require('i18n')

local _ = i18n.ptranslate

-- Core's two center trim modes. EFM_Helper.lua reads them as the cockpit loads.
local function trimMode()
    return DbOption.new():setValue(0):combo({DbOption.Item(_('Instant')):Value(0),
                                             DbOption.Item(_('Central Position')):Value(1)})
end

return {

    forceFeedback = DbOption.new():setValue(false):checkbox(),
	aimingMarkRemove	= DbOption.new():setValue(false):checkbox(),
	cyclicCenterTrimMode	= trimMode(),
	pedalCenterTrimMode		= trimMode(),
	proportionalCollective	= DbOption.new():setValue(true):checkbox(),
}
