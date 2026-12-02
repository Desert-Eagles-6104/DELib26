package frc.DELib26.CANBus;

import com.ctre.phoenix6.configs.ParentConfiguration;

public class ConfigurableCanDeviceConstants<T extends ParentConfiguration> extends CanDeviceConstants {
	private final T config;

	public ConfigurableCanDeviceConstants(int id, String bus, T config) {
		super(id, bus);
		this.config = config;
	}

	public T getConfig() {
		return this.config;
	}
}
